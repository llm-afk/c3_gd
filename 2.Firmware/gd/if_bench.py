"""Single GD B/C voltage sweep. No arguments: offline only. No automatic retry."""
import argparse, csv, json, struct, sys, time
from pathlib import Path
from sweep_csv import HEADER, decode, FAST_HZ

class Link:
    def __init__(self, serial, node):
        sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'3.Software'/'电机测试软件'))
        from app.can_driver.transport import Canable
        from app.can_driver.frame import CanFrame
        self.bus, self.frame, self.node = Canable(serial), CanFrame, node
        self.bus.open(sample_point=75, data_sample_point=75, one_shot=True)

    def sdo(self, idx, val=None):
        q=struct.pack('<BHBI',0x40 if val is None else 0x23,idx,0,val or 0)
        self.bus.send(self.frame(0x600+self.node,q))
        end=time.monotonic()+.035
        while time.monotonic()<end:
            f=self.bus.recv(.005)
            if not f: continue
            if f.is_error: raise RuntimeError('CAN error')
            if f.can_id!=0x580+self.node or f.data[1:4]!=q[1:4]: continue
            if len(f.data)!=8 or f.data[0] not in ((0x43,0x4b,0x4f) if val is None else (0x60,)):
                raise RuntimeError(f'SDO {idx:#x}: {f.data.hex()}')
            return int.from_bytes(f.data[4:8],'little')
        raise TimeoutError(hex(idx))

def require(ok,msg):
    if not ok: raise RuntimeError(msg)

def check(io,node,*,image=0x47440106):
    require(io(0x2040)==node and io(0x262a)==image and io(0x262c)==FAST_HZ,'wrong node or image')
    require(io(0x262b)==0 and io(0x2624) not in (1,2,3),'not idle')
    t0=io(0x2600)
    errs=[io(i) for i in (0x2606,0x2607)]
    time.sleep(.15)
    info={hex(i):io(i) for i in [0x2504,0x2505,*range(0x2600,0x2614),*range(0x2624,0x262d)]}
    print(f"采样 {FAST_HZ} Hz  母线 {info['0x260b']*102.3/4095:.2f} V  "
          f"有效位 {info['0x2601']&255:#x}  故障 {info['0x2504']:#x} / {info['0x2505']:#x}")
    require(0<(info['0x2600']-t0)&0xffffffff<FAST_HZ,'sampling stalled or reset')
    require(info['0x2613']==3 and not any(info[hex(i)] for i in (0x260f,0x2610,0x2612,0x262b)),'board fault')
    if image==0x41424333:
        require(info['0x2601']==7 and info['0x2611']==0x080808 and not info['0x2605'],'ABC config or A frames')
    require(info['0x2601']&255==(7 if image==0x41424333 else 6) and errs==[info['0x2606'],info['0x2607']],'B/C frames')
    require(not (info['0x2504']|info['0x2505'])&~0x1000,'faults')
    require(info['0x2628']==10000 and all(16<=info[k]<=4079 for k in ('0x260c','0x260d')),'NTC')
    return info

def acquire(io,params,direction,old,*,drag=False):
    for i,v in enumerate(params,0x2620):
        io(i,v)
        require(io(i)==v,'setting mismatch')
    deadline=time.monotonic()+params[3]/1000+1.5
    try:
        io(0x2624,0x49444131 if drag else 0x41524d31)
        require(io(0x2624)==1 and not io(0x262b),'arm rejected')
        io(0x2624,0x49444631 if drag else {'forward':0x46574431,'reverse':0x52455631}[direction])
        while True:
            start=time.monotonic()
            require(start<deadline,'deadline')
            state=io(0x2624)
            if state in (4,5,6,7): break
            require(state in (2,3),'unexpected state')
            try: io(0x2624,0x50494e47)
            except RuntimeError:
                if io(0x2624) in (4,5,6,7): break
                raise
            time.sleep(max(0,start+.020-time.monotonic()))
        require(io(0x262b)==0 and io(0x2629)==(old+1)&0xffffffff,'gate or run mismatch')
    except BaseException:
        try: io(0x2624,0)
        finally: raise

GATE_REASONS = (
    "无记录", "启动阶段未完成", "已有故障", "开环状态未激活", "电机温度无效",
    "驱动温度无效", "板级使能锁定", "BREAK", "死区或输出配置", "定时器未运行",
    "ADC0 越限", "ADC1 越限", "ADC0 看门狗未使能", "ADC1 看门狗未使能",
    "ADC0 越限中断未使能", "ADC1 越限中断未使能", "POEN 置位读回失败",
)

def export(io,out,*,drag=False):
    run,state,n=io(0x2629),io(0x2624),io(0x2625)
    gate=io(0x262b)
    print(f"试验 {run}  状态 {state}  POEN {gate}  数据 {n} 行  "
          f"故障 {io(0x2504):#x} / {io(0x2505):#x}  超期 {io(0x260f)}")
    require(not gate,'主输出未确认关闭')
    if state==6 and not n:
        try:
            code=io(0x2614)
        except (RuntimeError,TimeoutError) as exc:
            print(f"开桥诊断读取失败 {exc}")
        else:
            why=GATE_REASONS[code] if 0<=code<len(GATE_REASONS) else "未知"
            print(f"复位后首次开桥拦截 {code} {why}")
    require(state in (4,5,6,7) and 0<n<=128,'没有可导出的停机记录')
    buf=b''.join(io(0x2700+i).to_bytes(4,'little') for i in range(n*8))
    require((io(0x2629),io(0x2624),io(0x2625),io(0x262b))==(run,state,n,0),'trace changed')
    rows=list(decode(buf,n))
    header=HEADER
    if drag:
        header=HEADER[:2]+['Id_A','Iq_A','Ud_V','Uq_V']+HEADER[4:-1]+['Id_ref_A']
        rows=[(*r[:2],d/100,q/100,u/1000,v/1000,*r[4:10],
               *(x*10 for x in r[10:13]),r[13])
              for r,(d,q,u,v) in zip(rows,struct.iter_unpack('<4x4h20x',buf))]
    result=dict(hz=FAST_HZ,run=run,state=state,peak_ma=io(0x2627),settings=[io(i) for i in range(0x2620,0x2624)],
                faults=[io(0x2504),io(0x2505)],rows=n)
    for name,col,bit in [('B',6,2),('C',7,4)]:
        if drag: col+=2
        mask=10 if drag else 8
        steps=[((b[col]-a[col]+32768)%65536-32768) for a,b in zip(rows,rows[1:]) if a[mask]&b[mask]&bit]
        result[name]=dict(fresh=sum(bool(r[mask]&bit) for r in rows),
            adjacent_delta_deg=sum(steps)*360/65536,max_step_deg=max(map(abs,steps),default=0)*360/65536)
    with out.open('x',encoding='utf-8-sig',newline='') as f:
        w=csv.writer(f);w.writerow(header);w.writerows(rows)
    print(json.dumps(result))
    with out.with_suffix('.json').open('x') as f: json.dump(result,f,indent=2)
    require(state==4,'abnormal exit, trace saved')

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('action',choices=['check','run','export'])
    p.add_argument('--serial',required=True)
    p.add_argument('--node',type=int,required=True)
    p.add_argument('--out',type=Path)
    p.add_argument('--direction',choices=['forward','reverse'])
    p.add_argument('--id-drag',action='store_true',help='dedicated current drag image, forward only, first profile value in mA')
    p.add_argument('--profile',nargs=4,type=int,metavar=('mV_or_Id_mA','mHz','mA','ms'))
    p.add_argument('--bench-confirmed',action='store_true')
    a=p.parse_args()
    require(1<=a.node<=127,'node')
    if a.action!='check':
        require(a.out and a.out.suffix=='.csv' and a.out.parent.is_dir()
            and not a.out.exists() and not a.out.with_suffix('.json').exists(),'new CSV path required')
    image=0x49444433 if a.id_drag else 0x47440106
    limits=[50000,3000,50000,20000] if a.id_drag else [3000,10000,20000,5000]
    if a.action=='run':
        if a.id_drag:
            require(a.direction=='forward' and a.profile and a.profile[0]<=a.profile[2],'drag direction or trip margin')
        require(a.bench_confirmed and a.direction and a.profile and
            all(0<x<=y for x,y in zip(a.profile,limits)),'explicit bench confirmation and profile required')
    device=Link(a.serial,a.node)
    io=device.sdo
    try:
        if a.action=='export':
            require(io(0x2040)==a.node and io(0x262a)==image and io(0x262c)==FAST_HZ,'target')
        else:
            info=check(io,a.node,image=image)
            if a.action=='check':return
            require(info['0x2624'] in (0,4),'previous run did not finish normally')
            acquire(io,a.profile,a.direction,info['0x2629'],drag=a.id_drag)
        export(io,a.out,drag=a.id_drag)
    finally:
        device.bus.close()

if __name__=='__main__':
    try: main()
    except (RuntimeError, TimeoutError) as e:
        sys.exit(f"测试停止，{e}")
