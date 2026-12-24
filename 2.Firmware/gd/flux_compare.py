"""Seeded sensitivity study. Stationary measurement anchors are inputs, not flux truth."""
import sys
from pathlib import Path
import numpy as np
from flux_id import stationary, HZ, VOLTS, DT, solve, analyze

def compare(raw):
    rs,ld,lq,loss = stationary(raw)
    rng = np.random.default_rng(7105)
    n = 4096
    def rnd(s):
        return rng.normal(0,s,(n,1))
    def uniform(a,b):
        return rng.uniform(a,b,(n,1))
    truth = uniform(.0035,.0065)
    rt = rs*(1+uniform(-.04,.08))
    lt = ld*(1+rnd(.05))
    qt = lq*(1+rnd(.05))
    drop = loss*3/np.pi+uniform(-.04,.04)
    iq = uniform(0,1.25)
    w = 2*np.pi*HZ
    def model(d):
        i = d+1j*iq
        return rt*i+1j*w*(lt*d+1j*qt*iq+truth)+drop*i/abs(i)
    low = np.zeros_like(w*iq)
    high = low+10
    for _ in range(35):
        d = (low+high)/2
        below = abs(model(d))<VOLTS
        low = np.where(below,d,low)
        high = np.where(below,high,d)
    ok = (abs(abs(model(d))-VOLTS)<1e-6).all(axis=1)
    delay = 1.5+uniform(-.5,.5)
    i = (d+1j*iq)*VOLTS/model(d)*np.exp(-1j*w*DT*delay)
    i *= 1+rnd(.005)
    i += .02*(rng.normal(size=i.shape)+1j*rng.normal(size=i.shape))
    est = solve(i,HZ,VOLTS,rs,ld,lq,loss)
    print('Max modeled steady A',abs(i[ok]).max(axis=0))
    print('Feasible sets',ok.sum(),'/',n)
    print('Hz V mean_A | median_abs_error% p95_abs_error% (uncomp / comp / projection)')
    for k in range(5):
        z = est[:,k] if k<4 else np.median(est[:,1:],axis=1)
        err = abs(z/truth-1)*100
        label = ('%.0f %.2f %.2f'%(HZ[k],VOLTS[k],abs(i[ok,k]).mean())) if k<4 else '10Hz median'
        print(label,np.percentile(err[ok],[50,95],axis=0).T.round(3).tolist())
    for a,b in [(0,.5),(.5,1.),(1.,1.25)]:
        mask = ok & (iq[:,0]>=a) & (iq[:,0]<b)
        err = abs(est[:,3,:]/truth-1)*100
        print('Iq',a,b,'N',sum(mask),'1.05V P95',np.percentile(err[mask],95,axis=0).round(3))
    # Perfect synthetic case with unknown rotor angle and known current vector.
    a = np.zeros((4,10),dtype=[('d','<f4'),('q','<f4'),('energy','<f4'),('n','<u4')])
    a['n']=(10000/HZ)[:,None]

    psi=.005
    lo,hi=0,10
    for _ in range(50):
        d=(lo+hi)/2
        u=rs*d+loss*3/np.pi+1j*w*(ld*d+psi)
        lo,hi=np.where(abs(u)<VOLTS,d,lo),np.where(abs(u)<VOLTS,hi,d)
    i=d*VOLTS/u*np.exp(-1.5j*w*DT)
    a['d']=i.real[:,None]*a['n']
    a['q']=i.imag[:,None]*a['n']
    a['energy']=abs(i[:,None])**2*a['n']
    def read(rows):
        cycles=rows.shape[1]
        return analyze(raw,rows.tobytes()+bytes([1,100,cycles,0x54 if cycles==4 else 0x53]))[-1]
    assert abs(read(a)-psi)<1e-8
    assert abs(read(a[:,:4])-psi)<1e-8
    for field,value in [('energy',0),('n',1),('d',np.nan),('q',0)]:
        bad=a[:,:4].copy()
        bad[field][1]=value
        try: read(bad)
        except ValueError: continue
        raise AssertionError(field)
    print('PASS 5 mWb reconstruction and fault rejection')

if __name__=='__main__':
    compare(Path(sys.argv[1]).read_bytes())

