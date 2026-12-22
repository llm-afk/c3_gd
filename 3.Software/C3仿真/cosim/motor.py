"""Use the same PLECS controller ABI in Aalto's continuous drive simulator."""
import ctypes as c
import csv
import math,sys
from build import DLL,HERE
import numpy as np
from motulator.drive import model as m
from motulator.common.utils import complex2abc

Ptr=c.POINTER(c.c_double)
class State(c.Structure):
    _fields_=[('inputs',Ptr),('outputs',Ptr),('states',Ptr),('parameters',Ptr),
              ('time',c.c_double),('error',c.c_char_p),('user',c.c_void_p)]

Ts=50e-6
lib=c.CDLL(str(DLL))
sizes=(c.c_int*4)()
lib.plecsSetSizes.restype=None
lib.plecsSetSizes(sizes)
assert tuple(sizes)==(8,5,0,1)
for fn in (lib.plecsStart,lib.plecsOutput,lib.plecsTerminate):
    fn.argtypes=[c.POINTER(State)]
    fn.restype=None

class Controller:
    def __init__(self,offset,iq,torque):
        self.goal=torque
        self.s=State((c.c_double*8)(),(c.c_double*5)(),None,(c.c_double*1)(offset))
        self.iq=iq
        lib.plecsStart(c.byref(self.s))
        if self.s.error: raise RuntimeError(self.s.error)
    def get_enable(self): return True
    def post_process(self): return None
    def __call__(self,mdl,enabled):
        s=self.s
        s.time=mdl.t0
        mech=mdl.mechanics.out
        if self.goal is not None and .01 <= s.time < .045:
            self.iq+=.1*(self.goal-mdl.machine.out.tau_M)
        values=[*complex2abc(mdl.machine.out.i_s_ab),mdl.converter.out.u_dc,
                      16*mech.theta_M,16*mech.w_M,0,self.iq]
        for k,value in enumerate(values): s.inputs[k]=value
        lib.plecsOutput(c.byref(s))
        if s.error: raise RuntimeError(s.error)
        u=s.outputs[:3]
        if not all(0<=d<=1 for d in u): raise ValueError(u)
        return Ts,u

def point(rpm,offset,iq,match=False):
    w=rpm*math.tau/60*24
    par=m.SynchronousMachinePars(n_p=16,R_s=.0458,L_d=46.7e-6,L_q=48.5e-6,psi_f=.00525)
    mdl=m.Drive(m.SynchronousMachine(par),m.ExternalRotorSpeed(w),m.VoltageSourceConverter(u_dc=48))
    ctrl=Controller(offset,iq,math.copysign(5.04,iq) if match else None)
    try:
        result=m.Simulation(mdl,ctrl,show_progress=False).simulate(t_stop=.075)
    finally:
        lib.plecsTerminate(c.byref(ctrl.s))
    if not result.success: raise RuntimeError('integration failed')
    d=result.mdl
    mask=d.t>=.05
    times=d.t[mask]
    def mean(x): return float(np.trapezoid(x[mask],times)/(times[-1]-times[0]))
    i=d.machine.i_s_ab
    pin=mean(1.5*(d.converter.u_c_ab*i.conj()).real)
    pcu=mean(1.5*.0458*abs(i)**2)
    torque=mean(d.machine.tau_M)
    pout=w*torque
    err=pin-pcu-pout
    if not (0<pout<pin and abs(err)<.2): raise ValueError((pin,pout,pcu,err))
    if match and abs(torque-ctrl.goal)>.001: raise ValueError(torque)
    return [rpm,offset,ctrl.iq,mean(d.machine.i_s_dq.real),mean(d.machine.i_s_dq.imag),
            torque,pin,pcu,pout,100*pout/pin,err]

if __name__=='__main__':
    match="--match" in sys.argv
    rows=[]
    for direction in (1,-1):
        for deg in (0,-2,2,-5,5,-10,10):
            row=point(15*direction,deg,40*direction,match)
            rows.append(row)
            print(' '.join(f'{v:.5g}' for v in row),flush=True)
    out=HERE.parent/'results'
    out.mkdir(exist_ok=True)
    with (out/('motulator_matched.csv' if match else 'motulator.csv')).open('w',newline='') as f:
        csv.writer(f).writerows([['output_rpm','bias_deg','iq_cmd','id','iq','rotor_Nm',
            'ac_W','copper_W','rotor_W','motor_pct','balance_W'],*rows])
