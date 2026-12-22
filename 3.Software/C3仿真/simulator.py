"""Deterministic C3 virtual bench. No device discovery or hardware transport."""
import ctypes as C
import hashlib
import math
import os
from pathlib import Path
import runpy
import tempfile
import shutil
import subprocess
import sys
from typing import NamedTuple
from collections import deque

HERE = Path(__file__).resolve().parent
FW = HERE.parents[1] / '2.Firmware' / 'c3_app'
import struct

class CanFrame(NamedTuple):
    can_id:int
    data:bytes


def build():
    model = runpy.run_path(str(FW/'tests/model_sources.py'))
    src = HERE/'bench.c'
    key = hashlib.sha256(src.read_bytes())
    for folder in ('axis','app','tests'):
        for p in sorted((FW/folder).rglob('*')):
            if p.suffix in ('.c','.h','.py','.inc'):
                key.update(p.relative_to(FW).as_posix().encode())
                key.update(p.read_bytes())
    cache = HERE/'build'
    cache.mkdir(exist_ok=True)
    dll = cache/('bench-'+key.hexdigest()[:16]+'.dll')
    if not dll.exists():
        gcc = Path('C:/msys64/ucrt64/bin/gcc.exe')
        if not gcc.exists():
            gcc = Path(shutil.which('gcc') or 'gcc')
        work = tempfile.TemporaryDirectory()
        tmp = Path(work.name)/'model.dll'
        cmd = [gcc,*model['CFLAGS'],'-Itests','-shared','-static-libgcc', '-x','c','-','-DC3_SIM_BOOT',*(s for s in model['CONTROL'] if s != 'app/sys_update.c'),'-lm','-o',tmp]
        env = dict(os.environ, PATH=str(gcc.parent)+os.pathsep+os.environ['PATH'])
        result = subprocess.run(cmd,cwd=FW,env=env,input=src.read_bytes(),capture_output=True,timeout=90,
                                creationflags=subprocess.CREATE_NO_WINDOW)
        if result.returncode:
            raise RuntimeError(result.stderr.decode('utf8','replace')[-2000:])
        if dll.exists():
            tmp.unlink()
        else:
            tmp.replace(dll)
        work.cleanup()
    return dll


class Sample(NamedTuple):
    ms:int
    angle_rad:float
    rad_s:float
    torque_nm:float
    load_nm:float
    enabled:bool
    errors:int
    winding_c:float
    iq:float
    state:int
    counts:int
    rpm:float
    id_a:float
    friction_nm:float


class Bench:
    """One isolated model per process. Start a fresh process for a power cycle."""
    active=False
    def __init__(self, library=None, angle_deg=0):
        if Bench.active:
            raise RuntimeError('每个进程只运行一台虚拟 C3')
        self.lib=lib=C.CDLL(str(library or build()))
        lib.power_on.restype=lib.tick_ms.restype=lib.configure.restype=None
        lib.exchange_fd.argtypes=[C.c_uint,C.c_char_p,C.c_uint,C.c_void_p]
        lib.configure.argtypes=[C.c_int]+[C.c_double]*8
        lib.tick_ms.argtypes=[C.POINTER(C.c_double)]
        self.reply=C.create_string_buffer(64)
        self.raw=(C.c_double*11)()
        self.history=deque(maxlen=51)
        self.ms=0
        lib.power_on.argtypes=[C.c_int]
        self.offset=round(angle_deg*65536/(16*360))
        lib.power_on(self.offset)
        Bench.active=True
        self.set()

    def set(self, mode=0,target=0,volts=48,motor=25,board=25,winding=25,stiction=.5,coulomb=.3,viscous=.15):
        if mode not in range(5) or not all(map(math.isfinite,(target,volts,motor,board,winding,stiction,coulomb,viscous))):
            raise ValueError('无效仿真参数')
        if not (0<=coulomb<=stiction and viscous>=0 and 0<=volts<=100 and -40<=min(motor,board,winding)<=max(motor,board,winding)<=250
                and abs(target)<=500 and (mode!=1 or target>=0)):
            raise ValueError('仿真输入越界')
        self.lib.configure(int(mode),target,volts,motor,board,winding,stiction,coulomb,viscous)

    def step(self,n=1):
        if n<1: raise ValueError('需要正整数毫秒')
        for _ in range(n):
            self.lib.tick_ms(self.raw)
            self.ms+=1
            count=round(self.raw[0]/math.tau*8388608)%8388608
            if self.history:
                old,total=self.history[-1]
                total+=(count-old+4194304)%8388608-4194304
            else:
                total=0
            self.history.append((count,total))
        rpm=(total-self.history[0][1])*1200/8388608 if len(self.history)==51 else math.nan
        a,v,t,l,on,error,w,i,state,d,f=self.raw
        return Sample(self.ms,a,v,t,l,bool(on),int(error),w,i,int(state),count,rpm,d,f)

    def frame(self, address, payload=b''):
        value=self.lib.exchange_fd(address,payload,len(payload),self.reply)
        if value>=0:
            return CanFrame(value>>8,self.reply.raw[:value&255])

    def command(self,code):
        reply=self.frame(0x601,struct.pack('<BHBHxx',0x2b,0x2002,0,code))
        return reply.data==bytes.fromhex('60 02 20 00 00 00 00 00')

    def pdo(self,p=0,v=0,t=0,kp=0,kd=0):
        payload=struct.pack('<fffHH',p,v,t,round(kp*100),round(kd*100))
        x,y,z,motor,board,errors=struct.unpack('<fffhhI',self.frame(0x101,payload).data)
        return x,y,z,motor/10,board/10,errors
