"""Passive scope. Keep acquisition, disk logging and rollback outside the GUI process."""
import time, os, json, struct, ctypes, traceback, shutil
from pathlib import Path
import numpy as np
import session as s
import probe

HERE=Path(__file__).resolve().parent
ROOT=HERE/'records'
MAGIC=0x39504353
SIZE=52
HZ=10000
LABELS=['A_deg','B_deg','C_deg','Ia_A','Ib_A','Ic_A','Vbus_V','Motor_degC','Board_degC']

def decode(data):
    words=np.frombuffer(data,'<u4').reshape(-1,13)
    s.check((words[:,0]==MAGIC).all(),'RTT 帧头不匹配，已停止')
    return words[:,1],words[:,2:11].view('<f4')

def diagnostics(data):
    w=np.frombuffer(data,'<u4').reshape(-1,13)
    return np.column_stack([*(w[:,11]>>i&255 for i in (0,8,16)),w[:,12]&65535,w[:,12]>>16])

def pending(root,uid):
    result=[]
    for marker in root.glob('*/restore.required'):
        folder=marker.parent
        if (folder/'restored.ok').exists():continue
        if marker.read_text().strip()==uid:
            m=json.loads((folder/'backup.json').read_text())
            s.check(m['uid']==uid,'备份板号不匹配')
            result.append(folder)
    s.check(len(result)<=1,'同板存在多份待恢复备份，请先核对记录')
    return result[0] if result else None

def capture(j,path,meta,stop,say,seconds=None):
    j.set_speed(s.RTT_KHZ)
    j.rtt_start(block_address=meta['rtt'])
    try:
        start=last=time.monotonic()
        total=lost=0
        first=previous=None
        buf=(ctypes.c_ubyte*16384)()
        partial=b''
        # First drain the pre-attach backlog. Acquisition begins on the next full frame.
        discard=0
        while True:
            n=j._dll.JLINK_RTTERMINAL_Read(1,buf,len(buf))
            s.check(0<=n<=len(buf),'RTT 同步失败')
            discard+=n
            if n==0 and discard and discard%SIZE==0:break
            if stop.is_set():return
            if time.monotonic()-last>5:raise RuntimeError('等待示波器帧超时')
            if not n:time.sleep(.001)
        last=time.monotonic()
        with (path/'samples.bin').open('xb',buffering=0) as f:
            while not stop.is_set():
                now=time.monotonic()
                if seconds and first and now-first>=seconds:break
                if now-last>(2 if total else 5):raise RuntimeError('未收到连续 RTT 数据')
                n=j._dll.JLINK_RTTERMINAL_Read(1,buf,len(buf))
                s.check(0<=n<=len(buf),'J-Link RTT 读取失败')
                if not n:
                    time.sleep(.001);continue
                b=partial+ctypes.string_at(buf,n)
                k=len(b)//SIZE*SIZE
                partial=b[k:]
                if not k:continue
                seq,_=decode(b[:k])
                delta=np.diff(seq)
                s.check(np.all((delta>=1)&(delta<100000)),'采样序号异常')
                if previous is not None:
                    gap=(int(seq[0])-previous)&0xffffffff
                    s.check(0<gap<100000,'芯片重启或时间戳异常')
                    lost+=gap-1
                lost+=int(delta.sum())-len(delta)
                previous=int(seq[-1]);total+=len(seq)
                s.check(f.write(b[:k])==k,'记录写入不完整')
                last=time.monotonic()
                if first is None:
                    first=last
                    say('正在采集')
                if total%10000<len(seq) and shutil.disk_usage(path).free<128*1024**2:raise RuntimeError('磁盘剩余空间不足')
        say(f'采集结束  {total:,} 帧  ·  丢失 {lost:,} 帧')
    finally:
        j.rtt_stop()

def cycle(p,j,path,stop,say,expected=None,seconds=None):
    uid=p.identity(j)
    p.target(j,uid);s.idle(j)
    s.check(not expected or uid==expected,'目标板号不符')
    say('已识别 '+uid)
    old_task=pending(path.parent,uid)
    if old_task:
        say('发现上次未完成的任务，仅恢复原程序')
        s.restore(p,j,old_task,say)
        return
    for root in (HERE.parent/'编码器校准工装'/'records',HERE.parents[3]/'编码器校准工装'/'repo'/'3.Software'/'编码器校准工装'/'records'):
        s.check(not pending(root,uid),'请先在编码器校准工装恢复此板')
    meta=json.loads((HERE/'scope.json').read_text())
    data=(HERE/'scope.bin').read_bytes()
    s.check(meta['hz']==HZ and meta['fmt']=='<II9fIHH' and meta['sha256']==s.SHA(data),'示波器镜像校验失败')
    pair=p.images(data[:meta['boot_size']],data[8192:])
    say('正在双读备份 128 KiB')
    original=s.dump(p,j)
    s.check(s.dump(p,j)==original and original[7168:7184]==b'\xff'*16,'Flash 不稳定或存在升级请求')
    image=bytearray(original)
    for _,addr,block in pair:image[addr-s.BASE:addr-s.BASE+len(block)]=block
    s.check(image!=original,'当前已是示波器固件，请先核对备份')
    s.sync_write(path/'original.bin',original)
    s.sync_write(path/'backup.json',json.dumps(dict(uid=uid,sha256=s.SHA(original),scope=meta,channels=LABELS)).encode())
    if stop.is_set():return
    s.halt(p,j,uid)
    s.check(s.dump(p,j)==original,'备份后 Flash 变化，未换刷')
    s.sync_write(path/'restore.required',uid.encode())
    try:
        if stop.is_set():return
        say('正在装入失能示波器固件')
        s.write(p,j,uid,bytes(image))
        if stop.is_set():return
        j.reset(halt=False);time.sleep(.6);s.idle(j)
        s.check(not j.memory_read32(0x40012c20,1)[0]&0x555,'PWM 通道未关闭')
        capture(j,path,meta,stop,say,seconds)
    finally:
        s.restore(p,j,path,say)

def run(path,stop,events,expected=None,seconds=None):
    def say(msg):
        events.put(('status',msg))
        try:
            with (path/'run.log').open('a',encoding='utf8') as log:print(time.strftime('%H:%M:%S'),msg,file=log)
        except OSError:pass
    try:
        say('正在连接 J-Link')
        j=probe.driver()
        try:
            dev=j.connected_emulators()
            s.check(len(dev)==1,'请只连接一只 J-Link')
            probe.attach(j,dev[0].SerialNumber,s.FLASH_KHZ)
            cycle(probe,j,path,stop,say,expected,seconds)
        finally:j.close()
    except Exception as e:
        events.put(('error',str(e) or type(e).__name__))
        with (path/'run.log').open('a',encoding='utf8') as log:traceback.print_exc(file=log)
    finally:events.put(('end',None))

