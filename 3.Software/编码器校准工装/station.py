"""GD32C103CB. Only the explicit hardware paths open a probe."""
import os,json,time,hashlib,struct
from pathlib import Path
import numpy as np
HERE=Path(__file__).resolve().parent
SHA=lambda x:hashlib.sha256(x).hexdigest()
STAT=struct.Struct('<20I')
SIZE=131072
BASE=0x08000000
def check(ok,msg):
    if not ok:raise RuntimeError(msg)
def sync_write(file,data):
    with file.open('xb') as out:
        out.write(data);out.flush();os.fsync(out.fileno())
    check(file.read_bytes()==data,'文件回读失败')
def dump(p,j):
    return b''.join(p.read(j,BASE+i,4096) for i in range(0,SIZE,4096))
def idle(j):
    check(not j.memory_read32(0x40012c44,1)[0]&0xc000,'主输出或自动输出已启用，禁止操作')
def halt(p,j,uid):
    p.target(j,uid)
    idle(j)
    if not j.halted():j.halt()
    check(j.halted(),'暂停失败')
    idle(j)
def write(p,j,uid,data):
    p.target(j,uid)
    check(j.halted() and len(data)==SIZE,'目标状态异常')
    idle(j)
    check(j.flash(data,BASE)>=0,'Flash 写入失败')
    p.target(j,uid)
    check(j.halted() and dump(p,j)==data,'128 KiB 校验失败')
def restore(p,j,path,say):
    meta=json.loads((path/'backup.json').read_text())
    uid=meta['uid']
    old=(path/'original.bin').read_bytes()
    check(len(old)==SIZE and SHA(old)==meta['sha256'],'备份损坏')
    halt(p,j,uid)
    say('正在恢复原始 Flash，保持连接')
    write(p,j,uid,old)
    j.reset(halt=True)
    check(j.halted() and dump(p,j)==old,'复位校验失败')
    (path/'restored.ok').write_text(SHA(old))
    say('128 KiB 已恢复并复核，复位暂停，按现场规程重新上电')
def cycle(p,j,path,say,stop,calibrate,show):
    meta=json.loads((HERE/'image.json').read_text())
    payload=(HERE/'fixture.bin').read_bytes()
    check(SHA(payload)==meta['sha256'],'工装镜像和清单不符')
    n=meta['boot_size']
    check(49<=n<=7168 and payload[n:8192]==b'\xff'*(8192-n),'Boot 填充区异常')
    pair=p.images(payload[:n],payload[8192:])
    uid=p.identity(j)
    for pending in path.parent.glob('*/restore.required'):
        if pending.read_text().strip()==uid and not (pending.parent/'restored.ok').exists():
            raise RuntimeError('此板有未确认的恢复任务，请先选择恢复原始 Flash：'+str(pending.parent))
    say('目标 '+uid+'  ·  双读备份')
    p.target(j,uid)
    idle(j)
    old=dump(p,j)
    check(len(old)==SIZE and old==dump(p,j),'Flash 两次读取不一致')
    check(old[7168:7184]==b'\xff'*16,'存在升级请求，先完成原升级')
    sync_write(path/'image.json',(HERE/'image.json').read_bytes())
    sync_write(path/'original.bin',old)
    sync_write(path/'backup.json',json.dumps(dict(uid=uid,sha256=SHA(old)),indent=2).encode())
    image=bytearray(old)
    for _,addr,data in pair:image[addr-BASE:addr-BASE+len(data)]=data
    check(not stop.is_set(),'已取消')
    halt(p,j,uid)
    check(dump(p,j)==old,'备份后 Flash 发生变化，未烧录')
    sync_write(path/'restore.required',uid.encode())
    try:
        say('备份已验证，装入独立工装')
        write(p,j,uid,bytes(image))
        j.reset(halt=False)
        time.sleep(.8)
        idle(j)
        j.rtt_start(block_address=meta['rtt'])
        try:
            result=stream(j,path,say,stop,calibrate,show)
            say('未启动校准' if result is False else '已完成校准及后测' if calibrate else '已完成三路静态检测')
        finally:
            try: command(j,0)
            finally:
                time.sleep(.45)
                j.rtt_stop()
    finally:
        try:
            time.sleep(.25)
            restore(p,j,path,say)
        except Exception as e:
            raise RuntimeError('尚未确认恢复，请安全停机后用原备份恢复：'+str(e)) from e
def hardware(path,say,stop,calibrate,show,recovery=None):
    import probe as p
    j=p.driver()
    try:
        devices=j.connected_emulators()
        check(len(devices)==1,'请只连接一只 J-Link')
        p.attach(j,devices[0].SerialNumber,4000)
        if recovery:restore(p,j,recovery,say)
        else:cycle(p,j,path,say,stop,calibrate,show)
    finally:j.close()
def command(j,op):
    check(j.rtt_write(0,[202,113,op,op^255])==4,'RTT 下行不可用')
def rows(data):
    return np.frombuffer(data,dtype='<u2').reshape(-1,10)
def detect(data,mask):
    m=rows(data)
    result=[];good=0
    for k in range(3):
        valid=(m[:,8]&(1<<k))!=0
        span=np.ptp(np.unwrap(m[valid,k+5].astype(float),period=65536))*360/65536 if valid.any() else 360
        state='离线' if not valid.any() else '配置异常' if not mask&(1<<k) else '丢帧' if not valid.all() else '静止波动' if span>=3 else '正常'
        if state=='正常':good|=1<<k
        result.append(f'{state}  有效 {valid.mean():.1%}')
    return good,result
def settled(data,status):
    # Both gd_diag[0] and the RTT timestamps derive from latest.sequence.
    # Wait for a contiguous 400 ms window, allowing skew between RTT channels.
    n=len(data)//20
    if n<400 or status[1]<8000 or not status[17] or status[3]:return None
    tail=bytes(data[(n-400)*20:n*20])
    ticks=np.frombuffer(tail,dtype='<u4')[::5]
    if (ticks[0]<400000 or abs(int(ticks[-1])-100*status[1])>50000
        or np.any(np.diff(ticks)!=1000) or np.any(rows(tail)[:,9]!=65535)):
        return None
    return tail

class CalibrationFailed(RuntimeError):pass

def fault_description(s):
    reason=s[18]>>24
    lane,code=divmod(reason,16)
    if lane in (1,2) and 1<=code<=4:
        return '工装保护停止 · '+'AB'[lane-1]+' 路'+['','连续缺帧','单拍跳变','整圈跟转偏差','校准前状态异常'][code]
    return '工装保护停止 '+str(s)
def timed_out(s,mask,drops):
    return (s[2]==6 and not s[3] and s[14]==drops and not s[15] and s[16]==3 and not s[19]
            and any(s[5+i]==15 and s[9+i]==0 for i in range(2) if mask&(1<<i)))

class StartGate:
    def __init__(self):
        self.request=0
        self.valid=0

def stream(j,path,say,stop,calibrate,show):
    start=last=time.monotonic()
    gate=calibrate if isinstance(calibrate,StartGate) else None
    ready_at=None;last_check=0
    next_view=0;cursor=0
    ping=0;armed=None;pre=False;prev=None
    rx=bytearray();buf=bytearray();s=None
    with (path/'raw.bin').open('xb') as raw,(path/'status.bin').open('xb') as statuses:
        while True:
            now=time.monotonic()
            check(not stop.is_set(),'已请求停止')
            check(now-(armed or start)<240,'超过工装时限')
            check(now-last<(.095 if armed else 4),'RTT 状态超时')
            if armed and now-ping>=.02:
                command(j,8);ping=now
            part=bytes(j.rtt_read(1,8192))
            buf.extend(part);raw.write(part)
            chunk=bytes(j.rtt_read(0,2048));rx.extend(chunk);statuses.write(chunk)
            while len(rx)>=STAT.size:
                s=STAT.unpack_from(rx);del rx[:STAT.size]
                check(s[0]==0x31434645,'固件帧头不符')
                last=now
                if armed:
                    if timed_out(s,mask,drops):
                        say('校准未成功')
                        raise CalibrationFailed('校准未成功')
                    check(s[2]<5 and not s[15] and not s[19] and s[16]==3 and s[14]==drops,fault_description(s))
                    check(now-armed<.6 or s[2] in (3,4),'启动未通过')
                    if prev!=s[1]//5000:
                        prev=s[1]//5000
                        say(f'{now-armed:.1f} s   A 0x72={s[7]:02X} 0x16={s[9]:02X}   B 0x72={s[8]:02X} 0x16={s[10]:02X}')
            if calibrate and s and now>=next_view:
                end=len(buf)//20*20
                show('live',(s[1]/10000,s[12],s[13],b''.join(buf[i:i+20] for i in range(max(cursor,end-6000),end,100))))
                cursor=end;next_view=now+.1
            if s and not armed:
                if ready_at is not None and now-start>=120:return False
                check(ready_at is not None or now-start<6,'未收到稳定连续的失能数据，请核对采样与 RTT')
                if gate and now-last_check<.15:
                    time.sleep(.002)
                    continue
                last_check=now
                tail=settled(buf,s)
                if tail is None:
                    if gate and ready_at is not None:
                        check(now-ready_at<1,'失能记录中断')
                    time.sleep(.002)
                    continue
                good,labels=detect(tail,s[4])
                if gate and ready_at is not None:
                    ready_at=now
                    if gate.valid!=good:
                        gate.valid=good
                        show('channels',labels)
                        show('ready',good&3)
                    if not gate.request:continue
                    check(gate.request==(good&3),'通道状态变化，请重新检测')
                    check(not stop.is_set(),'已请求停止')
                else:
                    say('失能连续 400 ms · '+' / '.join(labels))
                show('channels',labels)
                if not calibrate:return
                if gate and ready_at is None:
                    ready_at=now
                    gate.valid=good
                    show('ready',good&3)
                    say('检测完成，点击开始校准。120 秒内未启动将恢复原程序。')
                    continue
                mask=good&3
                check(mask,'无可校准主通道，已跳过运动')
                check(s[2]==s[3]==s[15]==s[19]==0 and s[16:18]==(3,1) and 1100<s[11]<1550 and 816<s[12]<2700 and 827<s[13]<2700,'自检、母线或温度不合格')
                drops=s[14];armed=ping=now
                say('开始强拖  ·  '+('A+B' if mask==3 else 'AB'[mask-1]))
                check(not stop.is_set(),'已请求停止')
                command(j,mask)
            if armed and not pre and now-armed>20.8:
                pre=True
                show('pre',(bytes(buf[:len(buf)//20*20]),good))
            if armed and s[2]==4 and not s[3] and s[17]:
                check(all(s[5+i]==12 and s[9+i]==8 for i in range(2) if mask&(1<<i)),'ANLC 未验证')
                check(len(buf)%20==0,'RTT 尾帧不完整')
                show('done',(bytes(buf),good))
                return
            time.sleep(.002)
