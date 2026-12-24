"""Read GD_SCOPE_A captures without connecting to a board. Estimate the fixed-axis local RL response only."""
import argparse,json
from pathlib import Path
import numpy as np

def fit(i,u):
    # k -> k+1 uses the compare values for the second half of row k.
    X=np.column_stack((i[:-1],u[:-1],np.ones(len(i)-1)))
    (a,b,c),_,rank,_=np.linalg.lstsq(X,i[1:],rcond=None)
    residual=np.std(i[1:]-X@[a,b,c])
    if rank!=3 or not (0<a<1 and b>0) or np.std(u[:-1])<.05:
        raise ValueError('insufficient excitation or invalid response')
    r=(1-a)/b
    return dict(R_mOhm=r*1000,L_uH=-100*r/np.log(a),residual_A=residual)

def load(base):
    d=np.fromfile(base.with_suffix('.bin'),'<u2').reshape(28,134).astype(float)
    s=json.loads(base.with_suffix('.json').read_text())
    if len(s)==2:s=s[0];offset=s[3][0];bus=s[1][11]
    else:offset=s[6][0];bus=s[2][11]
    if not (d[0,-1]==2400 and np.all(np.diff(d[:,-1])==1) and np.all(d[:-1,3:6]==d[1:,:3])):
        raise ValueError('incomplete or discontinuous capture')
    raw=d[:,8:-1]
    if raw.min()<=0 or raw.max()>=4095:raise ValueError('ADC clipped')
    amps=(2048.-raw)*3.3/61.44-offset
    u=(d[:,3]-d[:,3:6].mean(1))*bus*102.3/4095/6000
    return amps,u

def report(base):
    amps,u=load(base)
    i=amps[:,50:76].mean(1)
    center=amps[:,61:64]
    return dict(file=base.name,center_A=center.mean(),sigma_A=center.std(),max_A=amps.max(),
                mean_U_command_V=u.mean(),**fit(i,u))
if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('captures',type=Path,nargs='+')
    args=p.parse_args()
    print(json.dumps([report(x) for x in args.captures],indent=2))
