"""No probe opened. Replays the real backup/restore and RTT host paths."""
import tempfile,threading,unittest
from unittest.mock import patch
import station as S
from station import Path,struct,np
from curves import simulation,curves
import probe as P

class Fake:
    def __init__(self):
        self.uid='1234'
        self.old=bytearray(b'\xff'*S.SIZE)
        self.old[8192:10000]=b'\xa5'*(10000-8192)
        self.old[-8:]=b'metadata'
        self.flash_data=bytes(self.old)
        self.paused=False;self.writes=0;self.bad=False
    def halted(self):return self.paused
    def halt(self):self.paused=True
    def reset(self,halt):self.paused=halt
    def memory_read32(self,a,n):return [0]
    def flash(self,data,addr):
        self.writes+=1;self.flash_data=data
        if self.bad and self.writes==1:self.flash_data=b'!'+data[1:]
        return len(data)
    def rtt_start(self,**args):pass
    def rtt_stop(self):pass
    def rtt_write(self,i,data):return len(data)
    identity=lambda self,j:self.uid
    def read(self,j,a,n):return self.flash_data[a-S.BASE:a-S.BASE+n]
    def target(self,j,uid):S.check(uid==self.uid,'UID')
    images=staticmethod(P.images)
class Bench(unittest.TestCase):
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
    def test_failure(self):
        with self.assertRaisesRegex(RuntimeError,'timeout'):self.session(RuntimeError('timeout'))
        self.assertEqual(self.j.flash_data,self.j.old)
    def test_corrupt(self):
        self.j.bad=True
        with self.assertRaisesRegex(RuntimeError,'校验失败'):self.session()
        self.assertEqual(self.j.flash_data,self.j.old)
    def test_channels(self):
        for mask in range(8):
            data=simulation(mask)
            idle=np.tile(S.rows(data)[0],(1000,1))
            self.assertEqual(S.detect(idle.tobytes(),mask)[0],mask)
            for post in (False,True):
                self.assertEqual(set(curves(data,mask,post)),{i for i in range(3) if mask&(1<<i)})
        with self.assertRaisesRegex(RuntimeError,'缺帧'):curves(data[:100000]+data[100020:],7,False)
    def test_startup(self):
        data=np.tile(S.rows(simulation())[0],(827,1))
        data[:,9]=65535
        data.view('<u4')[:,0]=np.arange(1,828)*1000
        data[:12,5:7]=1000
        data=np.delete(data,np.s_[329:389],axis=0)
        st=[0]*20;st[1]=8191;st[17]=1
        self.assertEqual(S.detect(data.tobytes(),7)[0],4)
        self.assertEqual(S.detect(S.settled(data.tobytes(),st),7)[0],7)
        data[-5,6]+=2000
        self.assertEqual(S.detect(S.settled(data.tobytes(),st),7)[0],5)
        self.assertIsNone(S.settled(np.delete(data,-20,axis=0).tobytes(),st))
        st[17]=0
        self.assertIsNone(S.settled(data.tobytes(),st))
    def test_stream(self):
        for mask in (7,6,5,3,4):
            folder=self.path/str(mask)
            folder.mkdir()
            sim=simulation(mask)
            idle=np.tile(S.rows(sim)[0],(1500,1))
            idle[:,9]=65535
            idle.view("<u4")[:,0]=np.arange(1,1501)*1000
            trace=idle.tobytes()+sim
            sent=[];events=[]
            class Clock:
                t=0
                def monotonic(self):return self.t
                def sleep(self,n):self.t+=.01
            clock=Clock()
            class RTT:
                tick=0
                def rtt_read(self,ch,n):
                    if ch:
                        self.tick+=10
                        return trace[(self.tick-10)*20:self.tick*20]
                    done=self.tick>=46500
                    state=4 if done else 3 if sent else 0
                    return S.STAT.pack(0x31434645,self.tick*10,state,int(state==3),mask,12,12,50,50,8,8,1320,2010,2120,0,0,3,int(state!=3),0,0)
                def rtt_write(self,ch,d):sent.append(d[2]);return 4
            with patch('station.time',clock):
                try:S.stream(RTT(),folder,lambda v:None,threading.Event(),True,lambda k,x:events.append(k))
                except RuntimeError as e:
                    if mask!=4:raise
                    self.assertIn('无可校准',str(e))
            if mask==4:self.assertFalse(sent)
            else:
                self.assertEqual(sent[0],mask&3)
                self.assertEqual(events,['channels','pre','done'])
if __name__=='__main__':unittest.main()
