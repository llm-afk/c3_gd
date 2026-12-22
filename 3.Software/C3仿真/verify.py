"""Run each case in a new process so firmware globals start from the same image."""
import csv
import json
import subprocess
import sys
from simulator import Bench as Model, Sample, HERE, FW, build
sys.path.insert(0,str(HERE.parent/'电机测试软件'))
from app.communication import sdo
from app.can_driver.frame import CanFrame

class Bench(Model):
    def sdo(self,request):
        return sdo.decode_response(request,self.frame(0x601,request).data)

from app.communication.drive_status import ENABLE, DISABLE, CALIBRATE, IDENTIFY, ZERO, CLEAR
from app.communication.iap import Transfer, Upgrade

def held(b,ms):
    while ms>500:
        b.step(500)
        assert b.frame(0x301)
        ms-=500
    return b.step(ms)

def can_timeout(b):
    bit=1<<20
    assert b.step(1000).errors==0
    assert b.step().errors==bit
    assert b.frame(0x302) is None
    assert b.step().errors==bit
    assert int.from_bytes(b.frame(0x301).data[20:28],"little")==0
    assert b.command(ENABLE)
    b.pdo(t=.5)
    assert b.step(1000).enabled
    assert b.frame(0x782) is None
    assert b.step().errors==bit
    assert not b.step(5).enabled
    assert b.frame(0x781) is None
    s=b.step(1000)
    assert not s.enabled and not s.errors,s
    assert b.step().errors==bit
    assert b.pdo()[-1]==0
    assert not b.step(10).enabled
    assert b.command(CALIBRATE)
    assert b.step(500).enabled
    assert b.frame(0x301)
    assert b.step(800).enabled
    s=b.step(210)
    assert not s.enabled and s.errors&bit,s
    assert b.pdo()[-1]==s.errors&~bit
    assert not b.step(50).enabled

def mit_limits(b):
    for idx, value in ((0x2205,2.0),(0x2206,1)):
        assert b.sdo(sdo.write_request(idx,value))
        assert b.sdo(sdo.read_request(idx))==value
    assert b.command(ENABLE)
    assert b.step(10).enabled
    for speed in (20,-20):
        for _ in range(250):
            reply=b.pdo(v=speed,kd=2)
            sample=b.step()
            assert sample.enabled and not sample.errors and not reply[-1]
        print("MIT",speed,"physical",sample.rad_s,sample.torque_nm,"host",reply[:3])
        assert sample.rad_s*speed<0 and reply[1]*speed>0
        assert abs(reply[1]+sample.rad_s)<.1
        # The drive reports Kt * Iq (fixture Kt=1). The shaft sensor excludes rotor inertia and friction.
        assert abs(reply[2]+sample.iq)<.1 and abs(abs(reply[2])-2)<.1
        assert abs(reply[0]+sample.angle_rad)<.01
    assert b.command(DISABLE)
    assert not b.step(100).enabled


def motion(b):
    assert b.command(ENABLE)
    with (HERE/'results'/'motion.csv').open('w',newline='') as f:
        writer=csv.writer(f)
        writer.writerow([*Sample._fields,'target_rad_s','pdo_pos','pdo_vel','pdo_torque','pdo_motor','pdo_board','pdo_fault'])
        for mode,load,v in [(0,0,4),(1,3,4),(1,3,-4)]:
            b.set(mode,load)
            for _ in range(2000):
                sample=b.step()
                reply=b.pdo(v=v,kd=5)
                assert not sample.errors and not reply[-1]
                writer.writerow([*sample,v,*reply])
            assert abs(sample.rpm-reply[1]*60/6.283185)<.2
            assert abs(sample.rad_s-(5*v-((load+.3) if v>0 else -(load+.3)))/5.35)<.1
            assert abs(sample.torque_nm+sample.load_nm-.2*sample.rad_s)<.1
    assert b.command(DISABLE)
    assert not b.step(50).enabled
    b.set(2,60)
    s=b.step(1000)
    assert 57<s.rpm<60 and not s.enabled

def friction(b):
    b.set(stiction=1,coulomb=.5,viscous=.15)
    for direction in (1,-1):
        b.set(2,direction*.4,stiction=1,coulomb=.5)
        s=b.step(100)
        assert s.rad_s==0 and abs(s.friction_nm-s.load_nm)<1e-6,s
        b.set(2,direction*15,stiction=1,coulomb=.5)
        s=b.step(800)
        assert direction*s.rpm>13 and abs(s.friction_nm-.15*s.rad_s-direction*.5)<.001,s
        b.set(stiction=1,coulomb=.5)
        s=b.step(2000)
        assert s.rad_s==0 and s.friction_nm==0,s
        b.set(4,direction*15)
        s=b.step(100)
        assert abs(s.torque_nm+s.friction_nm)<1e-6,s
        b.set(3)
        b.step(50)

def voltage(b):
    for idx,val in [(0x2279,24),(0x227a,60)]:
        assert b.sdo(sdo.write_request(idx,val))
        assert b.sdo(sdo.read_request(idx))==val
    for volts in [24,60]:
        assert b.command(ENABLE)
        assert b.step(20).enabled
        b.set(volts=volts)
        s=b.step(5)
        assert not s.enabled and s.errors==16 and b.pdo()[-1]==16
        assert not b.command(ENABLE)
        b.set()
        assert b.step(100).errors==16
        assert b.command(CLEAR)
        s=b.step(250)
        assert not s.errors and not s.enabled

def thermal(b):
    def check_empty():
        for idx in (0x2532,0x2533):
            assert b.sdo(sdo.read_request(idx))==0.0
    check_empty()
    b.set(3)
    assert b.command(ENABLE)
    b.pdo(t=20)
    assert b.step(800).enabled
    for temp in range(26,171):
        assert b.frame(0x301)
        b.set(3,winding=temp)
        s=b.step(50)
        assert s.enabled and not s.errors, (s,temp)
    estimate=b.sdo(sdo.read_request(0x2533))
    assert estimate>=150,estimate
    print("locked winding estimate",estimate)
    assert b.command(DISABLE)
    assert not held(b,5250).enabled
    check_empty()

def sensors(b):
    # Both NTC trips, then cool one channel at a time.
    assert b.command(ENABLE)
    assert b.step(20).enabled
    b.set(motor=151,board=101)
    s=b.step(20)
    assert not s.enabled and s.errors==(1<<9 | 1<<18)
    b.set(motor=105,board=71)
    assert b.step(300).errors
    b.set(motor=105,board=70)
    s=b.step(300)
    assert not s.enabled and not s.errors
    b.set(2,-60)
    samples=[b.step() for _ in range(2500)]
    assert any(v.counts-u.counts>4194304 for u,v in zip(samples,samples[1:]))
    assert all(-60<s.rpm<-57 for s in samples[1000:])

def commissioning(b):
    for cmd,idx,ms in [(CALIBRATE,0x2102,16000),(IDENTIFY,0x2103,26000),(ZERO,0x2101,100)]:
        assert b.command(cmd)
        s=held(b,ms)
        assert not s.errors and not s.enabled and b.sdo(sdo.read_request(idx))==2,s
    assert abs(b.sdo(sdo.read_request(0x2300))-.0458)<.002
    assert len(b.frame(0x301).data)==32

def task_results(b):
    def read(index):
        return b.sdo(sdo.read_request(index))

    def snapshot():
        return tuple(read(index) for index in range(0x2118,0x211e))

    def check(label):
        values = snapshot()
        assert values == tuple(expected), (label,values,expected)
        print(label, values, flush=True)

    expected = [0]*6
    b.step(50)
    check("cold boot")
    assert b.command(CALIBRATE)
    b.step(250)
    check("calibrating")
    held(b,9200)
    assert read(0x2102)==2
    expected[4] = read(0x2259) | (read(0x2255)<<16) | (read(0x2256)<<17)
    check("calibrated")
    assert b.command(IDENTIFY)
    b.step(70)
    check("identifying")
    b.step(900)
    assert read(0x2103)==2
    expected[:4] = (read(i) for i in range(0x2300,0x2304))
    assert all(x>0 for x in expected[:4])
    check("identified")
    for speed in (5,-3):
        b.set(4,speed)
        b.step(175)
        b.set(3)
        b.step(350)
        check("before zero")
        assert b.command(ZERO)
        b.step(100)
        assert read(0x2101)==2
        zero = read(0x2257) | (read(0x2258)<<16)
        assert zero and zero!=expected[5]
        expected[5] = zero
        check("zeroed")
    b.set()
    assert b.command(IDENTIFY)
    b.step(40)
    check("repeat identification")
    assert b.command(DISABLE)
    b.step(250)
    assert read(0x2103)==5
    check("cancelled")
    assert b.sdo(sdo.write_request(0x2300,.05))
    b.step(20)
    assert read(0x2300)!=expected[0]
    check("changed live Rs")
    for idx in range(0x2118,0x211e):
        assert b.frame(0x601,sdo.write_request(idx,1)).data[0]==0x80
    check("read-only")


def upgrade():
    bus=Bench()
    tx=Transfer(Upgrade(1,(FW/'build/c3_app.bin').read_bytes()))
    # A rejected upgrade must never implicitly disable the drive.
    from app.communication.iap import HEADER, TAG
    bus.step(50)
    assert bus.command(ENABLE) and bus.step(50).enabled
    probe=Transfer(Upgrade(1,tx.image))
    begin=probe.request(0)
    assert begin.can_id==0x681
    denied=bus.frame(begin.can_id,begin.data)
    assert denied.can_id==0x501 and denied.data[0]==0x80 and bus.step(10).enabled
    for mode,speed,torque in ((4,15,0),(3,0,4)):
        bus.set(mode,speed)
        bus.pdo(t=torque)
        assert bus.step(800).enabled
        denied=bus.frame(0x681,HEADER.pack(0x23,TAG,1,len(tx.image)))
        assert denied and denied.data[0]==0x80 and bus.step(10).enabled
    bus.pdo()
    assert bus.step(800).enabled
    for i in range(4000):
        frame=tx.request(i*.001)
        bus.step()
        answer=bus.frame(frame.can_id,frame.data)
        for _ in range(32):
            if answer: break
            bus.step()
            answer=bus.frame(0xffff)
        assert answer,(i,tx.cmd)
        if tx.cmd==1: assert not bus.step().enabled,answer
        tx.accept(CanFrame(answer.can_id,answer.data))
        if tx.done: break
    assert tx.done and tx.percent==100

def node_restart(b):
    b.step(20)
    assert b.sdo(sdo.write_request(0x2040,78))
    b.step(250)
    read=sdo.read_request(0x2040)
    assert b.frame(0x601,read) is None
    assert sdo.decode_response(read,b.frame(0x600+78,read).data)==78

CASES=dict(node_restart=node_restart,can_timeout=can_timeout,mit_limits=mit_limits,task_results=task_results,friction=friction,sensors=sensors,motion=motion,voltage=voltage,thermal=thermal,commissioning=commissioning,upgrade=upgrade)
if __name__=='__main__':
    if not __debug__: raise SystemExit('Tests require assertions')
    (HERE/'results').mkdir(exist_ok=True)
    if len(sys.argv)>1:
        case=sys.argv[1]
        if case=='upgrade': upgrade()
        else: CASES[case](Bench())
        print('PASS',case)
    else:
        library=build()
        results={}
        for name in [*CASES,'gui']:
            cmd=['test_gui.py'] if name=='gui' else ['verify.py',name]
            try:
                r=subprocess.run([sys.executable,'-B',*cmd],cwd=HERE,timeout=75)
                results[name]='PASS' if not r.returncode else 'FAIL'
            except subprocess.TimeoutExpired:
                results[name]='TIMEOUT'
        report=dict(model=library.name,tests=results)
        (HERE/'results/report.json').write_text(json.dumps(report,indent=2))
        print(report)
        sys.exit(any(v!='PASS' for v in results.values()))
