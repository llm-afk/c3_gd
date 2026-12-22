"""Fixed-speed dynamometer, one fresh firmware instance per point."""
import csv, subprocess, sys, json, math
from simulator import Bench, HERE, build

def measure(deg,sign,match):
    b=Bench(angle_deg=deg)
    b.set(4,sign*15)
    b.step(300)
    assert b.command(1)
    values=[]
    request=40
    # Match the virtual transducer, not the firmware's estimated torque.
    period=[]
    for k in range(1800):
        b.pdo(t=sign*request)
        s=b.step()
        if s.errors: raise RuntimeError(s)
        if match and k<800:
            period.append(sign*s.torque_nm)
            if len(period)==100:
                request+=40-sum(period)/100
                period.clear()
        if k>=800:
            assert s.enabled
            values.append((sign*s.torque_nm,s.id_a,s.iq,math.hypot(s.id_a,s.iq),s.rpm,1.5*.0458*(s.id_a**2+s.iq**2)))
    return [deg,b.offset*360/4096,*[sum(v)/len(v) for v in zip(*values)]]

if __name__=='__main__':
    if len(sys.argv)>2:
        print(json.dumps(measure(int(sys.argv[1]),int(sys.argv[2]),int(sys.argv[3]))))
    else:
        build()
        dest=HERE/'results'
        dest.mkdir(exist_ok=True)
        match=int('--match' in sys.argv)
        rows=[]
        for sign in (1,-1):
            for deg in (-10,-5,-2,0,2,5,10):
                row=json.loads(subprocess.check_output([sys.executable,'-B',__file__,str(deg),str(sign),str(match)]))
                print(*[round(x,4) for x in row])
                if match and abs(row[2]-40)>.002: raise ValueError(row)
                rows.append(row)
        with (dest/('matched.csv' if match else 'angle.csv')).open('w',newline='') as f:
            csv.writer(f).writerows([['deg_requested','deg_applied','torque_along_motion_nm','real_id_a','real_iq_a','current_a','rpm','copper_w'],*rows])
