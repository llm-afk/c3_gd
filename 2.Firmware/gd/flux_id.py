"""Offline GD sensorless FLP4/FLP5/FLP6 solver. SI, phase peak quantities. Never writes motor parameters."""
import sys
from pathlib import Path
import numpy as np

HZ = np.array([5., 10., 10., 10.])
OLD_VOLTS = np.array([.85, .85, .70, 1.])
VOLTS = np.array([1.05, 1., .95, 1.05])
DT = 1e-4

def require(ok, msg):
    if not ok:
        raise ValueError(msg)

def stationary(raw, scale=1.):
    a = np.frombuffer(raw, dtype=[('i','<f4',2),('n','<u4')])
    require(len(a)==84 and np.all(a['n'][:4]==300) and np.all(a['n'][4:]==35), 'DC/AC incomplete')
    x = a['i']/a['n'][:,None]
    dc = x[:4,0]
    hi, lo = dc[[0,3]].mean(), dc[[1,2]].mean()
    require(np.isfinite(x).all() and hi-lo>.35*scale and lo>0 and hi<10 and
            max(abs(dc[0]-dc[3]),abs(dc[1]-dc[2]))<min(.3,.15*(hi-lo)),'DC unstable')
    rs = .35*scale/(hi-lo)
    drop = .85*scale-rs*hi
    require(.01<rs<1 and 0<=drop<.50,'invalid resistance or voltage loss')
    ph = np.exp(-2j*np.pi*np.arange(20)/20)
    ls = []
    for k in range(4):
        f = x[4+k*20:24+k*20,k%2]@ph/10
        require(abs(f)>.03,'no AC response')
        z = -.30j*scale*ph[2]/f
        ls.append(DT*((z-rs*.5*(1+ph[1]))/(1-ph[1])).real)
    l = np.array(ls).reshape(2,2)
    require(np.all(l>0) and np.all(np.ptp(l,axis=0)<.2*l.mean(axis=0)), 'AC unstable')
    return rs,*l.mean(axis=0),drop

def solve(i, hz, voltage, rs, ld, lq, drop):
    # Mean applied voltage interval is 1.5 control ticks behind command.
    w = 2*np.pi*hz
    u = voltage*np.exp(-1.5j*w*DT)
    e = u-(rs+1j*w*lq)*i
    direction = i/np.abs(i)
    # Three-leg sign loss: stationary vector 4/3 vs rotating fundamental 4/pi.
    corrected = e-(3/np.pi)*drop*direction
    def flux(v):
        # E = j*w*[psi + (Ld-Lq)*Id] exp(j*rotor_angle)
        d = -1j*v/np.maximum(abs(v),1e-10)
        return abs(v)/w-(ld-lq)*(i*d.conjugate()).real
    perpendicular = (e*direction.conjugate()).imag/w-(ld-lq)*abs(i)
    return np.stack((flux(e),flux(corrected),perpendicular),axis=-1)

def profile(dynamic):
    require(len(dynamic) in (68,260,644),'incomplete rotation')
    div, percent, cycles, magic = dynamic[-4:]
    if magic in (0x56,0x57) and cycles==2:
        require(len(dynamic)==68 and 1<=div<=4 and 40<=percent<=100,'invalid short profile')
        return np.array([5.,-5.])/div, np.full(2,1.05*percent/100), percent/100
    require((magic,cycles) in ((0x53,10),(0x54,4)) and len(dynamic)==64*cycles+4 and 1<=div<=4 and 40<=percent<=100,'invalid sensorless profile')
    return HZ/div, VOLTS*(percent/100), percent/100

def analyze(static, dynamic):
    hz, volts, scale = profile(dynamic)
    params = stationary(static,scale)
    a = np.frombuffer(dynamic[:-4],dtype=[('d','<f4'),('q','<f4'),('energy','<f4'),('n','<u4')]).reshape(len(hz),-1)
    require(np.all(a['n']==np.rint((5000 if dynamic[-1]==0x57 else 10000)/abs(hz))[:,None]),'incomplete cycles')
    i = (a['d'].astype(float)+1j*a['q'])/a['n']
    require(np.all((abs(i)>.3)&(abs(i)<10)), 'invalid current')
    variance = a['energy']/a['n']-abs(i)**2
    require(np.all((variance>=-.01)&(variance<(.35*abs(i)+.30)**2)), 'excessive current ripple')
    # Conjugation maps the reverse electrical frame into the forward convention.
    i=np.where(hz[:,None]<0,i.conjugate(),i)
    hz=abs(hz)
    require(np.all((i.real>.3)&(-i.imag>.09*i.real)), 'insufficient quadrature signal')
    f = solve(i,hz[:,None],volts[:,None],*params)
    v = f[:,:,1]
    med = np.median(v,axis=1)
    result = np.median(med if len(hz)==2 else med[1:])
    require(np.all(np.isfinite(f)) and result>.0008 and
            np.all(abs(med-result)<.15*result) and
            np.all(np.std(v,axis=1)<.12*result) and
            np.all(f[:,:,2]>.65*result),'inconsistent EMF or excessive load')
    table = np.median(f,axis=1)
    if len(hz)==2:
        primary=table[:,2].mean()
        require(np.ptp(table[:,2])<.08*primary and abs(primary-result)<.1*result and
                np.std(f[:,:,2])<.08*primary,'bidirectional EMF disagreement')
        return params,abs(i.mean(axis=1)),table,primary
    # Primary: highest excitation projection, cross-checked against magnitude estimates.
    primary = table[3,2]
    require(abs(primary-result)<.10*result and np.std(f[3,:,2])<.08*primary,
            'projection disagrees with multi-level estimate')
    return params,abs(i.mean(axis=1)),table,primary

if __name__=='__main__':
    static,dynamic = (Path(f).read_bytes() for f in sys.argv[1:])
    p,amps,table,psi = analyze(static,dynamic)
    print('Rs, Ld, Lq, DC loss (SI)',p)
    print('Hz V A uncompensated compensated perpendicular (mWb)')
    print(np.column_stack((*profile(dynamic)[:2],amps,table*1000)))
    print('PM flux estimate (mWb)',psi*1000)

