"""Replay all contiguous FLP5 windows in a sensorless FLP4 record, offline only."""
from pathlib import Path
import sys
import numpy as np
from flux_id import analyze

def compare(static, dynamic):
    reference=analyze(static,dynamic)[-1]
    if len(dynamic)!=644:
        raise ValueError('expected 10-cycle FLP4 recording')
    windows=[]
    for start in range(7):
        compact=b''.join(dynamic[160*k+16*start:160*k+16*start+64] for k in range(4))
        compact+=dynamic[-4:-2]+bytes([4,0x54])
        psi=analyze(static,compact)[-1]
        windows.append(psi)
        print(f'{start+1}-{start+4}: {psi*1000:.5f} mWb')
    err=max(abs(np.asarray(windows)/reference-1))*100
    print(f'FLP4 {reference*1000:.5f} mWb, maximum relative difference {err:.3f}%')
    print('Window length only. New acceleration and settling are not captured by this replay.')

if __name__=='__main__':
    compare(*(Path(p).read_bytes() for p in sys.argv[1:]))

