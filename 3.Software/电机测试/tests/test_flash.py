import tempfile
import unittest
from pathlib import Path
from app import gd_flash as gd


class Target:
    def __init__(self):
        self.uid = bytes(range(12))
        self.mem = bytearray(b'\xff'*131072)
        self.mem[-1] = 42
        self.writes = []
        self.enabled = False
        self.corrupt = False

    def memory_read8(self, a, n):
        if a==0x1ffff7e8:
            return self.uid
        return self.mem[a-gd.BOOT:a-gd.BOOT+n]

    def memory_read32(self, a, n):
        return [{0xe000ed00:0x410fc241,0x40012c44:int(self.enabled)<<15}.get(a,0x17120410)]

    def memory_read16(self,a,n):
        return [128]

    def halted(self):
        return True

    def reset(self,halt):
        assert halt

    def flash(self,data,a):
        self.writes.append(a)
        self.mem[a-gd.BOOT:a-gd.BOOT+len(data)] = data
        if self.corrupt:
            self.mem[-1] = 0
        return len(data)


class FlashTests(unittest.TestCase):
    def test_repeat(self):
        c = gd.Contact()
        seq = ['a']*9+[None]*2+['a']*5+[None]*3+['a']*5+[None]*4+['b']*4
        self.assertEqual([x for x in seq if c.sample(x)], ['a','a','b'])

    def setUp(self):
        self.j = Target()
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.folder = Path(self.tmp.name)

    def write(self):
        gd.program(self.j,bytes(range(12)).hex().upper(),
                   [('Boot',gd.BOOT,b'boot'),('App',gd.APP,b'app')],lambda msg:None,self.folder)

    def test_backup_and_partitions(self):
        original = bytes(self.j.mem)
        self.write()
        self.assertEqual(next(self.folder.glob('*.bin')).read_bytes(),original)
        self.assertEqual(self.j.writes,[gd.APP,gd.BOOT])
        self.assertEqual(self.j.mem[7168:8192],original[7168:8192])
        self.assertEqual(self.j.mem[65536:],original[65536:])

    def test_enabled_or_pending(self):
        self.j.enabled = True
        with self.assertRaises(RuntimeError):
            self.write()
        self.j.enabled = False
        self.j.mem[7168] = 0
        with self.assertRaises(RuntimeError):
            self.write()
        self.assertFalse(self.j.writes)

    def test_corruption(self):
        self.j.corrupt = True
        with self.assertRaises(IOError):
            self.write()

    def test_disconnect(self):
        self.j.flash = lambda *_: (_ for _ in ()).throw(IOError('lost'))
        with self.assertRaises(IOError):
            self.write()
        self.assertEqual(len(list(self.folder.glob('*.bin'))),1)
