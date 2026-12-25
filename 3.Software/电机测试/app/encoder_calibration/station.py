"""GD32C103CB. Only the explicit hardware paths open a probe."""
import os,json,time,hashlib,struct
from pathlib import Path
import numpy as np
HERE=Path(__file__).resolve().parent
SHA=lambda x:hashlib.sha256(x).hexdigest()
STAT=struct.Struct('<38I')
SIZE=131072
BASE=0x08000000
FLASH_KHZ=1000
RTT_KHZ=15000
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
    # Installed pylink.halt() sleeps 1 s. The running App's 500 ms
    # watchdog may reset the core during that wait. Catch reset before App.
    if not j.halted():
        j.reset(halt=True)
    check(j.halted(),'复位后未能暂停 MCU，未开始本次写入')
    p.target(j,uid)
    idle(j)
def write(p,j,uid,data):
    j.set_speed(FLASH_KHZ)
    p.target(j,uid)
    check(j.halted() and len(data)==SIZE,'目标状态异常')
    idle(j)
    check(j.flash(data,BASE)>=0,'Flash 写入失败')
    p.target(j,uid)
    check(j.halted() and dump(p,j)==data,'128 KiB 校验失败')
class PendingRestore(RuntimeError):
    def __init__(self,folder,uid):
        self.folder,self.uid=folder,uid
        super().__init__('检测到本板未完成的恢复任务')

def restore(p,j,path,say):
    meta=json.loads((path/'backup.json').read_text())
    uid=meta['uid']
    old=(path/'original.bin').read_bytes()
    check(len(old)==SIZE and SHA(old)==meta['sha256'],'备份损坏')
    marker=path/'restore.required'
    if marker.exists():check(marker.read_text().strip()==uid,'备份板号不一致')
    j.set_speed(FLASH_KHZ)
    halt(p,j,uid)
    say('正在恢复原始 Flash，保持连接 · 1 MHz')
    current=dump(p,j)
    check(len(current)==SIZE and current==dump(p,j),'主 Flash 两次读取不一致')
    if current!=old:
        capture=path/('before-recovery-'+SHA(current)+'.bin')
        if not capture.exists():sync_write(capture,current)
        check(capture.read_bytes()==current,'恢复前快照校验失败')
        write(p,j,uid,old)
    else:say('主 Flash 已与备份一致，跳过擦写')
    j.reset(halt=True)
    check(j.halted() and dump(p,j)==old,'复位校验失败')
    idle(j)
    (path/'restored.ok').write_text(SHA(old))
    say('128 KiB 已恢复并复核，复位暂停，按现场规程重新上电')

DEFAULT_PROFILE=((2,0x0c),(2,0x14))

def profile_image(payload,params):
    import zlib
    check(len(params)==2 and all(axis in (1,2) and isinstance(gain,int) and 0<=gain<=255 for axis,gain in params),'增益配置超出范围')
    marker=b'GDABGAIN'+bytes((1,180,1,180))
    check(payload[8192:-39].count(marker)==1,'工装参数块未找到')
    offset=payload.index(marker,8192)+8
    payload=bytearray(payload)
    payload[offset:offset+4]=bytes(v for pair in params for v in pair)
    payload[-4:]=struct.pack('<I',zlib.crc32(payload[8192:-4]))
    return bytes(payload)

def profile_text(params):
    return '    '.join(f"{name} {'XY'[axis-1]}轴 0x{gain:02X}" for name,(axis,gain) in zip('AB',params))

def profile_matches(row,params,mask):
    return all((row[20]>>(16*i))&65535==(axis<<8|gain)
               for i,(axis,gain) in enumerate(params) if mask&(1<<i))

def fixture_magic(lane):
    return (0x33434645,0x31434645,0x35434645)[lane]

def cycle(p,j,path,say,stop,calibrate,show):
    lane=getattr(calibrate,'lane',2)
    check(lane==2,'此软件只支持 A/B 同时校准')
    source=HERE/'lane_ab'
    meta=json.loads((source/'image.json').read_text())
    check((meta.get('mask'),meta.get('ctrl'),meta.get('id_a'),meta.get('rpm'),meta.get('hz'),meta.get('gain'))==
          (lane+1,24,10,600,10000,['0xB4','0xB4','0x00']),'请使用对应通道的镜像')
    check(meta.get('vbus_lpf_hz')==100 and meta.get('vbus_trip_source')=='filtered' and meta.get('vbus_word11')=='raw_hi16_filtered_lo16','请使用配套的 100 Hz 工装镜像')
    check(meta.get('voltage')==[20,70] and meta.get('words')==38,'工装电压窗口或协议不匹配')
    check(meta.get('manual_b_mtp')==int(lane!=0) and meta.get('manual_ab_mask',0)==(3 if lane==2 else 0) and meta.get('initial_b_ctrl')==8*int(lane!=0) and meta.get('initial_a_ctrl',0)==8*int(lane!=1),'工装镜像版本不匹配')
    check('external_uid' not in meta,'请使用标准温保镜像')
    payload=(source/'fixture.bin').read_bytes()
    check(SHA(payload)==meta['sha256'],'工装镜像和清单不符')
    params=getattr(calibrate,'params',DEFAULT_PROFILE)
    check(meta.get('profile_version')==1,'请使用支持增益配置的固件')
    payload=profile_image(payload,params)
    meta.update(sha256=SHA(payload),gain=[f'0x{v:02X}' for _,v in params]+['0x00'],gain_axis=['XY'[i-1] for i,_ in params])
    n=meta['boot_size']
    check(49<=n<=7168 and payload[n:8192]==b'\xff'*(8192-n),'Boot 填充区异常')
    pair=p.images(payload[:n],payload[8192:])
    uid=p.identity(j)
    scope=HERE.parents[3]/'3.Software'/'参数查看'/'repo'/'3.Software'/'参数查看'/'records'
    check(not any(m.read_text().strip()==uid and not (m.parent/'restored.ok').exists()
                  for m in scope.glob('*/restore.required')),'请先在参数查看恢复此板')
    pending=[m.parent for m in path.parent.glob('*/restore.required')
             if m.read_text().strip()==uid and not (m.parent/'restored.ok').exists()]
    if pending:
        check(len(pending)==1,'同一板有多份待恢复备份，请手动核实后选择恢复原始 Flash')
        p.target(j,uid)
        idle(j)
        raise PendingRestore(pending[0],uid)
    say('目标 '+uid+'  ·  双读备份')
    p.target(j,uid)
    idle(j)
    old=dump(p,j)
    check(len(old)==SIZE and old==dump(p,j),'Flash 两次读取不一致')
    check(old[7168:7184]==b'\xff'*16,'存在升级请求，先完成原升级')
    sync_write(path/'tested.bin',payload)
    sync_write(path/'image.json',json.dumps(meta,indent=2).encode())
    sync_write(path/'original.bin',old)
    sync_write(path/'backup.json',json.dumps(dict(uid=uid,sha256=SHA(old)),indent=2).encode())
    image=bytearray(old)
    for _,addr,data in pair:image[addr-BASE:addr-BASE+len(data)]=data
    check(not stop.is_set(),'已取消')
    say('双读备份完成，复位暂停并核对原始 Flash')
    halt(p,j,uid)
    check(dump(p,j)==old,'备份后 Flash 发生变化，未烧录')
    check(j.halted(),'备份复核期间 MCU 已恢复运行，未烧录')
    idle(j)
    check(not stop.is_set(),'已取消')
    sync_write(path/'restore.required',uid.encode())
    try:
        say('备份已验证，装入独立工装 · 1 MHz')
        try:
            write(p,j,uid,bytes(image))
        except Exception as exc:
            say(f'工装烧录或校验失败 · {exc}')
            raise
        say('工装全片校验通过，启动失能采集')
        j.reset(halt=False)
        time.sleep(.8)
        idle(j)
        j.set_speed(RTT_KHZ)
        j.rtt_start(block_address=meta['rtt'])
        failed=False
        try:
            result=stream(j,path,say,stop,calibrate,show)
            say('未启动校准' if result is False else '已完成校准及后测' if calibrate else '已完成三路静态检测')
        except CalibrationFailed:
            failed=True
            raise
        finally:
            stopped=False
            try:
                command(j,0)
                stopped=True
            finally:
                if stopped and calibrate and (path/'status.bin').exists():
                    try:
                        row=capture_tail(j,path,say,lane)
                        if lane==2 and failed and row and dual_candidates(row) and not stop.is_set():
                            offer_mtp(j,path,say,stop,calibrate,show,row,uid)
                        if (lane==1 and failed and hasattr(calibrate,'decision') and row and eligible(row)
                                and not stop.is_set()):
                            offer_mtp(j,path,say,stop,calibrate,show,row,uid)
                    except Exception as e:
                        say('关桥复核或手动保存异常 · '+str(e))
                        if (path/'mtp-request.json').exists():show('mtp_result','写入结果未知，勿重试')
                else:time.sleep(.55)
                try:j.rtt_stop()
                finally:j.set_speed(FLASH_KHZ)
    finally:
        try:
            time.sleep(.25)
            restore(p,j,path,say)
        except Exception as e:
            try:say(f'恢复未确认 · {type(e).__name__} · {e}')
            except OSError:pass
            raise RuntimeError('尚未确认恢复，请安全停机后用原备份恢复：'+str(e)) from e
def capture_tail(j,path,say,lane=1):
    file=path/'status.bin'
    # Drain both rings while waiting for the final idle and register checks.
    until=time.monotonic()+.55
    with file.open('ab') as out:
        while time.monotonic()<until:
            j.rtt_read(1,8192)
            out.write(bytes(j.rtt_read(0,8192)))
            time.sleep(.012)
        out.write(bytes(j.rtt_read(0,8192)))
    data=file.read_bytes()
    n=len(data)//STAT.size
    if not n:return
    row=STAT.unpack_from(data,(n-1)*STAT.size)
    if row[0]!=fixture_magic(lane):return
    if row[5]==row[6]==3:
        say('未触发内部校准，跳过终态回读')
        return
    if lane==2:
        for i in (0,1):
            x=split_tail(row,i)
            pairs=list(zip(x[21:29:2],x[22:29:2]))
            ok=not x[3] and x[17] and x[20]==8 and all(max(p)<256 for p in pairs)
            sync_write(path/('AB'[i]+'-tail.json'),json.dumps(dict(valid=bool(ok),count=x[20],reg72_16=pairs)).encode())
            say('关桥后 '+'AB'[i]+' 0x72/0x16 · '+('  '.join(f'0x{a:02X}/0x{b:02X}' for a,b in pairs) if ok else '回读不完整'))
        return row
    if row[5+lane]<12:return
    name='AB'[lane]
    pairs=list(zip(row[21:29:2],row[22:29:2]))
    ok=not row[3] and row[17] and row[20]==8 and all(max(p)<256 for p in pairs)
    sync_write(path/f'{name}-tail.json',json.dumps(dict(valid=bool(ok),count=row[20],reg72_16=pairs)).encode())
    say(f'关桥后 {name} 0x72/0x16 · '+('  '.join(f'0x{x:02X}/0x{y:02X}' for x,y in pairs) if ok else '回读不完整'))

    return row if ok else None

def motor_open(raw):
    return 4000<=raw<=4095

def eligible(s):
    return (s[0]==0x31434645 and s[2]==6 and not s[3] and s[6]==13 and
            s[8]&0xf0==0x20 and s[10]==0 and not s[15] and s[16:18]==(3,1)
            and s[18]>>24==0 and not s[19] and s[20]==8 and not s[29]
            and all(0<=v<16 for v in s[21:29:2]) and not any(s[22:29:2])
            and bus_ok(s[11]) and (462<s[12]<2700 or motor_open(s[12])) and 473<s[13]<2700)

def split_tail(row,i):
    x=list(row)
    x[20:29]=[(v>>(16*i))&65535 for v in row[20:29]]
    return x

def dual_candidates(row):
    if row[0]!=fixture_magic(2) or any(v not in (12,13) for v in row[5:7]):return 0
    mask=0
    for i in (0,1):
        x=split_tail(row,i)
        if x[20]!=8 or any(v>=256 for v in x[21:29]):return 0
        if row[5+i]==12:
            if row[9+i]!=8 or row[7+i]&0xf0!=0x30:return 0
            continue
        # Apply the same final idle, ADC and four clean readbacks as for B.
        x[0],x[6],x[8],x[10]=fixture_magic(1),row[5+i],row[7+i],row[9+i]
        if not eligible(tuple(x)):return 0
        mask|=1<<i
    return mask

def lane_names(mask):
    return '/'.join('AB'[i] for i in range(2) if mask&(1<<i))

def outcome(row):
    return '   '.join('AB'[i]+{12:' 已完成',13:' 未达标',14:' 异常',15:' 超时'}.get(row[5+i],' 未确认') for i in (0,1))

def offer_mtp(j,path,say,stop,gate,show,row,uid):
    dual=row[0]==fixture_magic(2)
    options=dual_candidates(row) if dual else 2 if eligible(row) else 0
    if not options or gate.request!=(3 if dual else 2) or gate.decision or stop.is_set():return
    stat=path/'status.bin'
    rem=stat.stat().st_size%STAT.size
    rx=bytearray(stat.read_bytes()[-rem:] if rem else b'')
    def read_status():
        j.rtt_read(1,8192)
        chunk=bytes(j.rtt_read(0,8192))
        if chunk:
            with stat.open('ab') as out:out.write(chunk)
            rx.extend(chunk)
        while len(rx)>=STAT.size:
            r=STAT.unpack_from(rx)
            del rx[:STAT.size]
            check(r[0]==row[0],'状态同步异常')
            yield r
    say('已关桥 · '+lane_names(options)+' 未达标，等待选择是否写入 MTP')
    deadline=time.monotonic()+65
    show('mtp_prompt',(uid,row[7:9],deadline,options) if dual else (uid,row[8],deadline))
    last=time.monotonic()
    confirmed_tick=None
    try:
        while not stop.is_set() and gate.decision>=0 and time.monotonic()<deadline:
            for r in read_status():
                check((dual_candidates(r)==options and tuple(r[5:11])==tuple(row[5:11]) if dual else eligible(r) and r[8]==row[8]) and r[1]>row[1],'终态或失能状态变化，取消写入')
                row=r
                last=time.monotonic()
            if gate.decision>0:
                if confirmed_tick is None:confirmed_tick=row[1]
                elif row[1]>confirmed_tick:break
            check(time.monotonic()-last<.5,'失能状态超时，取消写入')
            time.sleep(.015)
        else:
            say('未选择写入 MTP')
            return
        if stop.is_set() or gate.decision<=0 or time.monotonic()>=deadline:return
        choice=gate.decision if dual else 2
        check(choice in (1,2,3) and choice&options==choice,'通道选择无效')
        names=lane_names(choice)
        idle(j)
        sync_write(path/'mtp-request.json',json.dumps(dict(uid=uid,encoder=names,reg72=row[7:9] if dual else row[8],confirmed_at=time.time())).encode())
        if stop.is_set():return
        show('phase',f'正在写入 {names} MTP，请勿断电或拔出 J-Link')
        result='写入结果未知，勿重试'
        start=time.monotonic()
        try:
            command(j,0xd0|choice if dual else 0xB7)
            while time.monotonic()-start<2:
                code=0
                for r in read_status():
                    check(not r[3],'主输出状态异常')
                    code=r[20]>>16
                    if dual:
                        codes={i:(r[20]>>(8+16*i))&255 for i in (0,1) if choice&(1<<i)}
                        code=0
                        if all(v in (2,3,4) for v in codes.values()) or 3 in codes.values():
                            result=' · '.join('AB'[i]+{2:' 已发送，掉电保存待核实',3:' 结果未知，勿重试',4:' 拒绝写入'}.get(v,' 未确认') for i,v in codes.items())
                            code=-1
                if code==-1:break
                if code in (2,3,4):
                    result={2:'B 写入命令已发送，寄存器回读正常，掉电保存待核实',
                            3:'B 写入结果未知，勿重试',4:'工装拒绝写入，未发送 MTP 命令'}[code]
                    break
                time.sleep(.015)
        finally:
            # Never restore/reset while a possibly delivered write is settling.
            time.sleep(max(0,1.5-(time.monotonic()-start)))
        say(result)
        show('mtp_result',result)
        sync_write(path/'mtp-result.json',json.dumps(dict(result=result),ensure_ascii=False).encode())
    finally:
        show('mtp_close',None)

def hardware(path,say,stop,calibrate,show,recovery=None):
    from . import probe as p
    j=p.driver()
    try:
        devices=j.connected_emulators()
        check(len(devices)==1,'请只连接一只 J-Link')
        p.attach(j,devices[0].SerialNumber,FLASH_KHZ)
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
        result.append(state)
    return good,result
def display_bus(word):
    # Old captures have only the instantaneous ADC in the low half.
    return (word & 65535) * 102.3 / 4095

def bus_ok(word):
    return 20 < display_bus(word) < 70

def monitor_only(s):
    return (s[29]==0x80000000 and s[2]==s[3]==s[19]==0 and s[16]==3
            and s[15] in (0,1<<11) and bus_ok(s[11]))

def settled(data,status):
    # Both gd_diag[0] and the RTT timestamps derive from latest.sequence.
    # Wait for a contiguous 400 ms window, allowing skew between RTT channels.
    n=len(data)//20
    if n<4000 or status[1]<8000 or (not status[17] and not monitor_only(status)) or status[3]:return None
    tail=bytes(data[(n-4000)*20:n*20])
    ticks=np.frombuffer(tail,dtype='<u4')[::5]
    if (ticks[0]<400000 or abs(int(ticks[-1])-100*status[1])>50000
        or np.any(np.diff(ticks)!=100) or np.any(rows(tail)[:,9]!=65535)):
        return None
    return tail

class CalibrationFailed(RuntimeError):pass

def fault_description(s):
    if s[2]==7 and s[15]&0x100:
        return '强拖心跳超时（100 ms，0x0100），已停止。请检查 J-Link 连接与电脑负载。'
    if len(s)>=38 and s[29]&32:
        return f'母线保护停止 · 触发原码 {s[31]&65535} · {(s[31]&65535)*102.3/4095:.2f} V'
    reason=s[18]>>24
    lane,code=divmod(reason,16)
    if lane in (1,2) and 1<=code<=4:
        return '工装保护停止 · '+'AB'[lane-1]+' 路'+['','连续缺帧','持续或重复跳变','整圈跟转偏差','校准前状态异常'][code]
    return '工装保护停止 '+str(s)
def timed_out(s,mask,drops):
    return (s[2]==6 and not s[3] and s[14]==drops and not s[15] and s[16]==3 and not s[19]
            and any(s[5+i]==15 and s[9+i]==0 for i in range(2) if mask&(1<<i)))

def rates(data,mask,stationary=None):
    # Counts are for actual angle transfers. Scheduled register slots are not errors.
    flags=rows(data)[:,8]
    result=[]
    for i in range(3):
        active=(flags&(8<<i))==0 if i<2 else np.ones(len(flags),dtype=bool)
        n=int(active.sum())
        ok=int(np.count_nonzero(active & ((flags&(1<<i))!=0)))
        crc=int(np.count_nonzero(active & ((flags&(512<<i))!=0)))
        label='离线' if not ok else '配置异常' if not mask&(1<<i) else '异常' if ok<n else '正常'
        if stationary and stationary[i]=='静止波动' and label=='正常':label='静止波动'
        result.append(f'{label}  错帧 {100*(n-ok)/max(1,n):.2f}%  CRC {100*crc/n:.2f}%' if ok else '离线  错帧 100%  CRC —')
    return result

def idle_failure(s):
    if s[15] & (1 << 11):
        channels=[]
        for name,raw in (("电机",s[12]),("驱动板",s[13])):
            if raw>=4080 or raw<=15:
                channels.append(name)
        label="、".join(channels)
        return (f"失能自检未通过 · {label}NTC 异常（故障 0x{s[15]:04X}）"
                f" · 电机 ADC {s[12]}，驱动板 ADC {s[13]}。请断电检查温度传感器接线。")
    if s[15] or s[19]:
        return f"失能自检未通过 · 故障 0x{s[15]:04X} · 门控 {s[19]}"
    return "未收到连续失能数据"

def start_temperature_ok(s):
    motor_ok=816<s[12]<2700 or motor_open(s[12])
    return motor_ok and 827<s[13]<2700

def ready_reason(s,lane=1):
    if lane==2:return ready_reason(s,0) or ready_reason(s,1)
    if s[29]&0x80000000:return 'NTC 异常 · 仅检测三路，禁止校准'
    if s[2] or s[3] or not s[17]:return '等待失能'
    if s[15] or s[16]!=3 or s[19]:return '驱动器自检未通过'
    if not bus_ok(s[11]):return '母线超出启动范围'
    if not start_temperature_ok(s):return '温度或 NTC 不符合启动条件'
    if s[5+lane]!=3 or s[9+lane]!=8 or (s[18]>>(8*lane))&255!=6 or not s[4]&(1<<lane):return 'AB'[lane]+' 配置未就绪'
    return ''

def monitoring_mask(s,lane=2):
    # During ANLC the selected arm bit clears by design. Only the display uses this.
    if lane==2:return monitoring_mask(s,0)|monitoring_mask(s,1)
    return s[4] | ((1<<lane) if 4<=s[5+lane]<=13 else 0)

class StartGate:
    def __init__(self):
        self.request=0
        self.valid=0

def stream(j,path,say,stop,calibrate,show):
    start=last=time.monotonic()
    gate=calibrate if hasattr(calibrate,'request') else None
    lane=getattr(gate,'lane',2)
    name=('A','B','A/B')[lane]
    lanes=(0,1) if lane==2 else (lane,)
    def regs(s):
        return '   '.join(f"{'AB'[i]} 0x72={s[7+i]:02X}  0x16={s[9+i]:02X}" for i in lanes)
    magic=fixture_magic(lane)
    ready_at=None;last_check=0;cal_tick=None;post_tick=None
    next_view=0;cursor=0
    ping=0;armed=None;prev=None;stable_since=None;last_drop=None;next_rates=0;mask=lane+1
    rx=bytearray();buf=bytearray();s=None
    with (path/'raw.bin').open('xb') as raw,(path/'status.bin').open('xb') as statuses:
        while True:
            now=time.monotonic()
            check(not stop.is_set(),'已请求停止')
            check(now-(armed or start)<240,'超过工装时限')
            check(now-last<(.095 if armed else 4),'RTT 状态超时')
            if armed and now-ping>=.02:
                command(j,8)
                sent_at=time.monotonic()
                if sent_at-ping>.05:say(f'主机心跳间隔 {(sent_at-ping)*1000:.1f} ms，写入耗时 {(sent_at-now)*1000:.1f} ms')
                ping=now
            part=bytes(j.rtt_read(1,8192))
            buf.extend(part);raw.write(part)
            chunk=bytes(j.rtt_read(0,2048));rx.extend(chunk);statuses.write(chunk)
            while len(rx)>=STAT.size:
                s=STAT.unpack_from(rx);del rx[:STAT.size]
                check(s[0]==magic,'固件帧头不符')
                last=now
                if armed:
                    if any(s[5+i]==7 for i in lanes) and cal_tick is None:cal_tick=s[1]
                    if all(s[5+i]==12 for i in lanes) and post_tick is None:post_tick=s[1]
                    if timed_out(s,mask,drops) or (any(s[5+i] in (13,15) for i in lanes) and s[2]==6 and s[14]==drops and s[16]==3 and not s[3] and not s[15] and not s[19]):
                        say('终态 '+regs(s))
                        if lane==2:
                            show('ab_result',outcome(s))
                            say(outcome(s))
                        end=len(buf)//20*20
                        if end>cursor:show('live',(s[1]/10000,s[12],s[13],bytes(buf[cursor:end])))
                        say('校准未成功')
                        raise CalibrationFailed('校准未成功')
                    check(s[2]<5 and not s[15] and not s[19] and s[16]==3 and s[14]==drops,fault_description(s))
                    check(now-armed<.6 or s[2] in (3,4),'启动未通过')
                    if prev!=s[1]//5000:
                        prev=s[1]//5000
                        say(f'{now-armed:.1f} s   '+regs(s))
            end=len(buf)//20*20
            if armed:
                check(end>=20 and abs(int.from_bytes(buf[end-20:end-16],'little')-100*s[1])<65000,'RTT 数据与状态不同步')
            done=armed and s and s[2]==4 and not s[3] and s[17]
            if s and (now>=next_view or done) and end>cursor:
                show('live',(s[1]/10000,s[12],s[13],bytes(buf[cursor:end])))
                cursor=end;next_view=now+.08
            if armed:
                if now>=next_rates and end:
                    show('channels',rates(bytes(buf[max(0,end-200000):end]),monitoring_mask(s,lane)))
                    elapsed=now-armed
                    if post_tick is not None:
                        dt=(s[1]-post_tick)/10000
                        info='验证补偿 · ANLC 开' if dt<16 else '减速停机'
                    elif cal_tick is not None:
                        dt=(s[1]-cal_tick)/10000
                        info=f'{name} 校准 · ANLC {"开" if all(s[9+i]&8 for i in lanes) else "部分关闭"}   {dt:.1f} / 180 s   ·   指令 {dt*10:.0f} 圈'
                    else:info='对齐与升速' if elapsed<5.3 else '采集基线 · ANLC 开'
                    show('phase',f'{info}    |    母线 {display_bus(s[11]):.1f} V    |    {regs(s)}')
                    next_rates=now+.25
                if done:
                    check(all(s[5+i]==12 and s[9+i]==8 and (s[7+i]&0xf0)==0x30 for i in lanes),f'{name} 补偿未确认')
                    check(len(buf)%20==0,'RTT 尾帧不完整')
                    show('done',None)
                    return
            elif s and now>=last_check:
                last_check=now+.1
                if ready_at is not None and now-ready_at>=120:
                    if gate:gate.valid=0
                    show('ready',0)
                    return False
                if last_drop!=s[14]:
                    stable_since=None;last_drop=s[14]
                tail=settled(buf,s)
                if tail is None:
                    stable_since=None
                    if gate:
                        gate.valid=0;show('ready',0)
                    check(ready_at is None or not gate or not gate.request,'启动前数据中断')
                    if (now-start>=8 if ready_at is None else now-last_good>=1):
                        reason=idle_failure(s)
                        say(reason)
                        raise RuntimeError(reason)
                else:
                    last_good=now
                    if stable_since is None:stable_since=now
                    good,labels=detect(tail,s[4])
                    recent=bytes(buf[max(0,end-200000):end])
                    labels=rates(recent,s[4],labels)
                    show('channels',labels)
                    stable=(now-stable_since>=1.1 and len(recent)==200000 and
                            np.all(np.diff(np.frombuffer(recent,'<u4')[::5])==100))
                    reason=ready_reason(s,lane)
                    if not reason and gate and hasattr(gate,'params') and not profile_matches(s,gate.params,mask):
                        reason='增益轴或增益回读不符'
                    if stable and gate and hasattr(gate,'params') and not getattr(gate,'logged_profile',False):
                        say('配置回读 '+ '  '.join(f"{name} 0x12低三位={(s[20]>>(16*i+8))&7} 0x11=0x{(s[20]>>(16*i))&255:02X}" if s[4]&(1<<i) else name+' 未确认' for i,name in enumerate('AB')))
                        gate.logged_profile=True
                    valid=mask if stable and (good&mask)==mask and np.all((rows(recent)[:,8]&mask)==mask) and not reason else 0
                    if gate:
                        info=reason or (f'{name} 就绪' if valid else f'等待 {name} 静止且连续有效')
                        if motor_open(s[12]) and not reason:info+=' · 电机 NTC 未接'
                        left=max(0,120-int(now-ready_at)) if ready_at is not None else 120
                        show('phase',f'失能检测   ·   {info}    |    母线 {display_bus(s[11]):.1f} V    |    {left} s 后自动恢复')
                    if gate:
                        gate.valid=valid
                        show('ready',valid)
                    if ready_at is None:
                        check(now-start<8,'10 kHz 采集不连续，请检查 RTT 带宽')
                        if stable:
                            ready_at=now
                            say('失能监测 · 最近 1 秒 · '+' / '.join(labels))
                            if monitor_only(s):
                                say(idle_failure(s) if s[15] else ready_reason(s,lane))
                            if not calibrate:return
                            check(gate is not None,f'必须手动确认 {name} 校准')
                            if monitor_only(s):
                                say('仅检测三路 · 已锁定校准 · 120 秒后恢复原程序')
                            else:
                                say(f'失能监测中 · {name} 静止合格后可开始 · 120 秒未操作将恢复原程序')
                    if gate and gate.request:
                        check(ready_at is not None and gate.request==valid==mask,f'{name} 未就绪或状态变化')
                        check(s[2]==s[3]==s[15]==s[19]==0 and s[16:18]==(3,1) and bus_ok(s[11]) and start_temperature_ok(s),'自检、母线或温度不合格')
                        check(not stop.is_set(),'已请求停止')
                        say(f'{name} 强拖 · 10 A · 600 rpm · 50 A 跳闸')
                        drops=s[14];armed=ping=now
                        command(j,mask)
            time.sleep(.001)
