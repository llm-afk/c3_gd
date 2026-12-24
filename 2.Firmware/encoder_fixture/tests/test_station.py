"""No probe opened. Replays the real backup/restore and RTT host paths."""
import tempfile,threading,unittest
from unittest.mock import patch
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[3]/'3.Software/编码器校准工装'))
import station as S
from station import Path,struct,np
from curves import Turns
import probe as P

class Fake:
    def __init__(self):
        self.uid='1234'
        self.old=bytearray(b'\xff'*S.SIZE)
        self.old[8192:10000]=b'\xa5'*(10000-8192)
        self.old[-8:]=b'metadata'
        self.flash_data=bytes(self.old)
        self.paused=False;self.writes=0;self.bad=False
    def set_speed(self,hz):self.speed=hz
    def halted(self):return self.paused
    def halt(self):self.paused=True
    def reset(self,halt):self.paused=halt
    def memory_read32(self,a,n):return [0]
    def flash(self,data,addr):
        assert self.speed==1000
        self.writes+=1;self.flash_data=data
        if self.bad and self.writes==1:self.flash_data=b'!'+data[1:]
        return len(data)
    def rtt_start(self,**args):assert self.speed==15000
    def rtt_stop(self):pass
    def rtt_write(self,i,data):return len(data)
    identity=lambda self,j:self.uid
    def read(self,j,a,n):return self.flash_data[a-S.BASE:a-S.BASE+n]
    def target(self,j,uid):S.check(uid==self.uid,'UID')
    images=staticmethod(P.images)
class Bench(unittest.TestCase):
    def test_ntc_monitor_only(self):
        s=[0]*38
        s[1],s[11],s[12],s[13],s[15],s[16],s[29]=9000,1302,4095,2025,2048,3,1<<31
        data=np.zeros((4000,10),dtype='<u2')
        data.view('<u4')[:,0]=np.arange(5001,9001)*100
        data[:,9]=65535
        self.assertIsNotNone(S.settled(data.tobytes(),s))
        self.assertFalse(S.eligible(s))
        self.assertIn("禁止校准",S.ready_reason(s))
        for idx,value in [(29,0),(2,3),(3,1),(15,2049),(16,1),(19,1),(11,1)]:
            bad=s.copy()
            bad[idx]=value
            self.assertIsNone(S.settled(data.tobytes(),bad))
        s[15],s[17]=0,1
        self.assertIn("禁止校准",S.ready_reason(s))

    def test_idle_failure(self):
        s=[0]*38
        self.assertEqual(S.idle_failure(s),"未收到连续失能数据")
        s[12],s[13],s[15]=4087,2025,2048
        self.assertIn("电机NTC 异常",S.idle_failure(s))
        self.assertIn("0x0800",S.idle_failure(s))
        s[12],s[13]=2025,4095
        self.assertIn("驱动板NTC 异常",S.idle_failure(s))

    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.path=Path(self.tmp.name)
        self.j=Fake()
    def session(self,error=None):
        with patch('station.time.sleep'),patch('station.stream',side_effect=error):
            S.cycle(self.j,self.j,self.path,lambda msg:None,threading.Event(),True,None)
    def test_restore(self):
        self.session()
        self.assertEqual(self.j.flash_data,self.j.old)
        self.assertEqual(self.j.writes,2)
        self.j.uid='5678'
        with self.assertRaisesRegex(RuntimeError,'UID'):S.restore(self.j,self.j,self.path,print)
        self.j.uid='1234'
        (self.path/'original.bin').write_bytes(b'broken')
        with self.assertRaisesRegex(RuntimeError,'损坏'):S.restore(self.j,self.j,self.path,print)
        self.assertEqual(self.j.writes,2)
    def test_pending_recovery(self):
        self.session()
        (self.path/'restored.ok').unlink()
        # Isolate the pending marker under the test's private record root.
        rec=self.path/'backup'
        rec.mkdir()
        for name in ('original.bin','backup.json','restore.required'):
            (self.path/name).rename(rec/name)
        self.path=self.path/'retry'
        self.path.mkdir()
        with self.assertRaises(S.PendingRestore) as ex:self.session()
        self.assertEqual(ex.exception.folder,rec)
        S.restore(self.j,self.j,rec,lambda x:None)
        self.assertEqual(self.j.writes,2)
        self.assertTrue((rec/'restored.ok').exists())
        self.j.flash_data=b'x'*S.SIZE
        S.restore(self.j,self.j,rec,lambda x:None)
        self.assertEqual(self.j.writes,3)
        self.assertEqual(self.j.flash_data,self.j.old)

    def test_failure(self):
        with self.assertRaisesRegex(RuntimeError,'timeout'):self.session(RuntimeError('timeout'))
        self.assertEqual(self.j.flash_data,self.j.old)
    def test_corrupt(self):
        self.j.bad=True
        with self.assertRaisesRegex(RuntimeError,'校验失败'):self.session()
        self.assertEqual(self.j.flash_data,self.j.old)
    def test_bus(self):
        for code in range(4096):
            self.assertEqual(S.bus_ok(code), 20*40950 < code*1023 < 70*40950)
    def test_rates(self):
        m=np.zeros((10000,10),dtype='<u2')
        m[:,8]=3
        m[1,8]=1|16
        m[2,8]=1|1024
        labels=S.rates(m.tobytes(),7)
        self.assertIn('0.00%',labels[0])
        self.assertIn('错帧 0.01%  CRC 0.01%',labels[1])
        self.assertIn('100%',labels[2])

    def test_spectrum_reference(self):
        from curves import Spectrum,PERIOD
        from matplotlib.figure import Figure
        chart=Spectrum(Figure().subplots())
        turns=Turns()
        i=np.arange(PERIOD*101)
        data=np.zeros((len(i),10),dtype='<u2')
        data.view('<u4')[:,0]=i*100
        data[:,8]=2
        data[51*PERIOD:,8]|=32
        data[:,4]=np.rint((i%100)*65536/100)
        y=i*.36+85+np.where(i<51*PERIOD,4,1)*np.sin(4*np.pi*i/PERIOD)
        data[:,6]=np.rint((y%360)*65536/360)
        for row in np.split(data,101):turns.turn(row)
        ref=turns.base_spectrum
        self.assertIs(ref,turns.dense[50])
        chart.update(turns.dense[51],ref)
        self.assertEqual(len(chart.line.get_xdata()),0)
        self.assertEqual(len(chart.reference.get_xdata()),3000)
        chart.update(turns.dense[-1],ref)
        self.assertAlmostEqual(chart.reference.get_ydata()[99],4,delta=.01)
        self.assertAlmostEqual(chart.line.get_ydata()[99],1,delta=.01)
        self.assertGreater(chart.ax.get_ylim()[1],4)
        chart.update(None)
        self.assertEqual(len(chart.reference.get_xdata()),0)

    def test_rolling(self):
        from curves import RollingFFT,PERIOD
        fft=RollingFFT()
        valid=np.ones(PERIOD,bool)
        for i in range(51):
            t=(np.arange(PERIOD)+i*PERIOD)*2*np.pi/10000
            y=5+2*np.sin(183.2*t)+.5*np.cos(20*t)
            a=fft.add(i*100000,'基线',y,valid)
            if i<49:self.assertIsNone(a)
            else:
                self.assertEqual(len(a),3000)
                self.assertEqual(a.argmax()+1,916)
                self.assertAlmostEqual(a[915],2)
                self.assertAlmostEqual(a[99],.5)
        self.assertIsNone(fft.add(5100000,'校准',y,valid))
        self.assertIsNone(fft.add(5300000,'校准',y,valid))
        self.assertEqual(len(fft.parts),1)

    def test_spectrum(self):
        from curves import order_spectrum,PERIOD
        t=np.arange(PERIOD)*2*np.pi/PERIOD
        e=11+2.5*np.sin(18*t)+.75*np.cos(2*t)
        valid=np.ones(PERIOD,bool)
        expected=np.zeros(60)
        expected[17]=2.5
        expected[1]=.75
        np.testing.assert_allclose(order_spectrum(e,valid),expected,atol=1e-10)
        valid[[0,30,750]]=False
        np.testing.assert_allclose(order_spectrum(e[valid],valid),expected,atol=.001)

    def test_turns(self):
        n=53000+1000*6
        t=np.arange(n)
        data=np.zeros((n,10),dtype='<u2')
        data.view('<u4')[:,0]=t*100
        data[:,8]=2
        data[55000:,8]|=32
        data[57000:,8]|=64
        data[56001,8]=16|32
        data[:,4]=np.rint((t%100)*65536/100)
        for direction in [1,-1]:
            data[:,6]=np.rint(((direction*t*.36+80+np.where(t>=55000,2,0))%360)*65536/360)
            a=Turns()
            for i in range(0,n,827):a.feed(data[i:i+827].tobytes())
            self.assertEqual(len(a.history),6)
            self.assertLess(a.base[2],.02)
            self.assertAlmostEqual(a.latest[2],2,delta=.02)
            self.assertEqual(a.latest[1],'验证')
        with self.assertRaises(ValueError):a.feed(data[:500].tobytes())

    def test_running_b_not_confused_with_start_permission(self):
        state=[0]*38
        state[4]=5
        state[6]=7
        self.assertEqual(S.monitoring_mask(state),7)
        self.assertEqual(state[4],5)
        state[6]=14
        self.assertEqual(S.monitoring_mask(state),5)

    def test_preflight(self):
        state=[0]*38
        state[4]=2
        state[6]=3
        state[10]=8
        state[11:14]=[1320,2000,2000]
        state[16:19]=[3,1,6<<8]
        self.assertFalse(S.ready_reason(state))
        for idx,value in [(4,5),(6,7),(10,0),(10,24),(2,2),(3,1),(15,1),(11,800),(12,816),(13,827),(16,0),(17,0),(18,0),(19,1)]:
            bad=state.copy()
            bad[idx]=value
            self.assertTrue(S.ready_reason(bad))

    def test_manual_b(self):
        row=(0x31434645,1390591,6,0,5,3,13,2,34,0,0,1305,1588,1842,3334,0,3,1,525830,0,8,*([2,0]*4),*([0]*9))
        self.assertTrue(S.eligible(row))
        for k,val in [(0,0),(2,3),(3,1),(6,12),(6,15),(8,50),(10,24),(11,0),(15,2),(16,7),(17,0),(19,1),(20,7),(21,34),(22,8),(29,1)]:
            self.assertFalse(S.eligible(row[:k]+(val,)+row[k+1:]))
        for choice,reply in [(1,2),(1,0),(-1,0),(0,0),(1,4)]:
            path=self.path/f'{choice}_{reply}';path.mkdir()
            (path/'status.bin').write_bytes(S.STAT.pack(*row))
            gate=S.StartGate();gate.request=2;gate.decision=0
            sent=[];events={}
            class Clock:
                t=0
                def monotonic(self):return self.t
                time=monotonic
                def sleep(self,n):self.t+=max(n,.1)
            class Device(Fake):
                values=list(row)
                def rtt_read(self,ch,n):
                    if ch:return b''
                    self.values[1]+=200
                    if sent:self.values[20]=8+(reply<<16)
                    return S.STAT.pack(*self.values)
                def rtt_write(self,ch,data):sent.append(data[2]);return 4
            def show(k,x):
                events[k]=x
                if k=='mtp_prompt':gate.decision=choice
            with patch('station.time',Clock()):
                S.offer_mtp(Device(),path,lambda v:None,threading.Event(),gate,show,row,'611B5336')
            self.assertEqual(sent,[0xb7] if choice==1 else [])
            self.assertIn('mtp_close',events)
            if sent:self.assertIn({0:'未知',2:'待核实',4:'拒绝'}[reply],events['mtp_result'])

    def test_external_identity_and_restore(self):
        gate=S.StartGate()
        gate.external=True
        def run():
            S.cycle(self.j,self.j,self.path,lambda msg:None,threading.Event(),gate,None)
        with patch('station.time.sleep'),patch('station.stream'):
            with self.assertRaisesRegex(RuntimeError,'254D5336'):run()
            self.assertEqual(self.j.writes,0)
            self.j.uid=S.EXTERNAL_UID
            run()
            self.assertEqual(self.j.writes,2)
            self.assertEqual(self.j.flash_data,self.j.old)

    def test_external_temp(self):
        row=[0]*38
        row[0]=S.EXTERNAL_MAGIC
        row[12:14]=[4095,2025]
        self.assertTrue(S.start_temperature_ok(row))
        for idx,val in [(0,0x31434645),(12,3999),(13,827),(13,2700)]:
            bad=row.copy()
            bad[idx]=val
            self.assertFalse(S.start_temperature_ok(bad))

    def test_stream(self):
        for mask in [7,2,6,5,0,3]:
            folder=self.path/str(mask);folder.mkdir()
            gate=S.StartGate();gate.external=mask==3;sent=[]; events=[]
            class Clock:
                t=0
                def monotonic(self):return self.t
                def sleep(self,n):self.t+=.01
            class RTT:
                tick=0
                def rtt_read(self,ch,n):
                    if ch:
                        self.tick+=100
                        m=np.zeros((100,10),dtype='<u2')
                        m.view('<u4')[:,0]=np.arange(self.tick-99,self.tick+1)*100
                        m[:,8]=mask;m[:,9]=10000 if sent else 65535
                        return m.tobytes()
                    done=self.tick>=50000 and sent
                    state=4 if done else 3 if sent else 0
                    return S.STAT.pack(S.EXTERNAL_MAGIC if gate.external else 0x31434645,self.tick,state,int(state==3),mask,3,12 if done else 3,2,50 if done else 2,0,8,1320,4095 if gate.external else 2010,2120,0,0,3,int(state!=3),0x080606,0,8,*([50,8]*4),*([0]*9))
                def rtt_write(self,ch,d):sent.append(d[2]);return 4
            stop=threading.Event()
            def show(k,x):
                events.append(k)
                if k=='ready':
                    self.assertEqual(x,mask&2 if gate.valid else 0)
                    if x:gate.request=x
                    elif 'channels' in events and not mask&2:stop.set()
            with patch('station.time',Clock()):
                if mask&2:
                    S.stream(RTT(),folder,lambda v:None,stop,gate,show)
                    self.assertEqual(sent[0],0x42 if gate.external else 2)
                    self.assertEqual(sent.count(0x42 if gate.external else 2),1)
                    self.assertIn('done',events)
                else:
                    with self.assertRaisesRegex(RuntimeError,'停止'):
                        S.stream(RTT(),folder,lambda v:None,stop,gate,show)
                    self.assertFalse(sent)
if __name__=='__main__':unittest.main()
