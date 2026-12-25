import tempfile, threading, unittest
from pathlib import Path
from unittest.mock import patch
import probe as P, session as S, transport as T
from trace_data import envelope, Recording
import numpy as np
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
class Tests(unittest.TestCase):
    def test_peak(self):
        t=np.arange(300000)
        y=np.zeros(len(t))
        y[100:120]=np.nan
        y[2]=1;y[3]=-7;y[121]=4;y[-2]=-12
        x,v=envelope(t,y,893)
        for i in [2,3,121,len(t)-2]:self.assertIn(i,x)
        self.assertTrue(np.isnan(v).any())
    def test_log(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'frames'
            seq=[4294967294,4294967295,0,3]
            p.write_bytes(b''.join(T.struct.pack('<II9fIHH',T.MAGIC,k,*range(9),0,2000,3000) for k in seq))
            r=Recording(p);r.refresh()
            self.assertEqual(r.lost,2)
            t,v=r.window(r.last,1)
            self.assertTrue(np.isnan(v[-2]).all())
            r.export(p.with_suffix('.csv'))
    def exercise(self,failure):
        j=Fake()
        with tempfile.TemporaryDirectory() as d,patch('transport.time.sleep'),patch('transport.capture') as cap:
            p=Path(d)/'1';p.mkdir()
            args=(j,j,p,threading.Event(),lambda s:None)
            if failure:
                cap.side_effect=IOError('USB')
                with patch('session.restore',side_effect=IOError('USB')):
                    with self.assertRaises(IOError):T.cycle(*args)
                self.assertEqual(T.pending(p.parent,j.uid),p)
                self.assertIsNone(T.pending(p.parent,'other'))
                q=Path(d)/'2';q.mkdir()
                T.cycle(j,j,q,*args[3:])
                self.assertFalse((q/'original.bin').exists())
            else:T.cycle(*args)
            self.assertEqual(j.writes,2)
            self.assertEqual(j.flash_data,bytes(j.old))
            self.assertTrue(j.halted())
            self.assertIsNone(T.pending(p.parent,j.uid))
    def test_normal(self):self.exercise(False)
    def test_interrupted(self):self.exercise(True)
if __name__=='__main__':unittest.main()
