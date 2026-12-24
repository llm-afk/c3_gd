"""Host motor-in-loop regression. No device access. SI units."""
from pathlib import Path
import subprocess as sp
import tempfile,sys
short="--short" in sys.argv
import numpy as np
from flux_id import analyze
root=Path(__file__).resolve().parents[1]
cases=[
 ('GD',100,1,.1205,137,147,.005,10),
 ('lowR',50,2,.0458,41,51,.0056,16),
 ('mid',100,2,.19,220,300,.014,7),
 ('highL',100,4,.65,800,1100,.023,4),
 ('over',100,1,.0458,41,51,.0056,16),
 ('locked',100,1,.1205,137,147,.005,10)]
cmd='gcc -std=c11 -O2 -Wall -Wextra -Werror -DC3_GD -DGD_SWEEP -DGD_VPROBE -DGD_FLUX_PROBE -DGD_DYNAMIC_PAIR -DGD_A2_RUN -DGD_SHORT_BC -DC3_ENCODER_LAYOUT=2 -Igd -Ic3_app/tests/stubs -Ic3_app/axis -Ic3_app/app -Ic3_app/platform/gd gd/flux_plant.c c3_app/axis/axis_defaults.c c3_app/axis/axis_current_loop.c c3_app/axis/axis_misc.c -lm'.split()
if short: cmd.append('-DGD_FLUX_SHORT')
with tempfile.TemporaryDirectory() as tmp:
    for name,percent,div,r,ld,lq,pm,pp in cases:
        exe=Path(tmp)/f'plant_{percent}_{div}.exe'
        if not exe.exists():
            sp.run(cmd+[f'-DGD_FLUX_PERCENT={percent}',f'-DGD_FLUX_DIV={div}','-o',exe],cwd=root,check=True)
        for theta,J,load,sigma in [(0,.0003,.003,.02),(1,.0005,.015,.08),(-2,.001,.025,.2)]:
            motor=[r,ld*1e-6,lq*1e-6,pm,pp,1e6 if name=='locked' else J,load,.19,theta,sigma]
            proc=sp.run([exe,*map(str,motor)],capture_output=True,timeout=15)
            print(name,theta,proc.stderr.decode(),end=' ')
            if proc.returncode==3:
                detail=proc.stderr.decode()
                if name=='locked':
                    assert ('tick 14599 ' if short else 'tick 20999 ') in detail and float(detail.split()[-1])<10
                elif name=='over':
                    assert float(detail.split()[-1])>=10
                else:
                    raise AssertionError(detail)
                print('STOP')
                continue
            proc.check_returncode()
            assert name not in ('over','locked')
            try:
                params,amps,table,psi=analyze(proc.stdout[:1008],proc.stdout[1008:])
            except ValueError as err:
                raise AssertionError((name,theta,str(err))) from err
            errors=100*(np.array([*params[:3],psi])/motor[:4]-1)
            print('errors %',errors.round(2))
            assert np.all(abs(errors)<[3,3,10,5]),(name,theta,errors)
        if name=='GD':
            repeat=[]
            for seed in range(1,13):
                # Same motor, varied initial angle and independent ADC noise.
                motor=[r,ld*1e-6,lq*1e-6,pm,pp,.0005,.015,.19,(seed-6.5)*.45,.20,seed,0]
                proc=sp.run([exe,*map(str,motor)],capture_output=True,timeout=15,check=True)
                data=proc.stdout
                params,_,_,psi=analyze(data[:1008],data[1008:])
                repeat.append([*params[:3],psi])
            err=100*(np.array(repeat)/motor[:4]-1)
            print('repeatability std %, max abs %',err.std(0).round(3),abs(err).max(0).round(3))
            assert np.all(abs(err).max(0)<[3,5,6,5])
            for tick in ((15200,16200,21600,22600) if short else (24000,38500,45000,50500)):
                proc=sp.run([exe,*map(str,motor[:-1]),str(tick)],capture_output=True,timeout=15)
                assert proc.returncode==3 and not proc.stdout,(tick,proc.stderr)
                print('lock tick',tick,proc.stderr.decode())
            for invalid in (data[1008:-1],data[1008:-4]+bytes(4),bytes(len(data)-1012)+data[-4:]):
                try:
                    analyze(data[:1008],invalid)
                except ValueError:
                    continue
                raise AssertionError('invalid record accepted')
print('PASS 12 repeats, 4 mid-run locks and 3 malformed records')
print('PASS 12 motor cases, 3 overcurrent stops, 3 stall stops')
