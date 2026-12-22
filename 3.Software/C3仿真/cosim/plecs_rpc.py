"""PLECS Standalone RPC adapter. No network access beyond localhost."""
import argparse,csv,math,xmlrpc.client
from pathlib import Path
from build import HERE

def summarize(result):
    t=result['Time']
    y=result['Values']
    if len(t)!=len(y) and len(y)==4 and all(len(col)==len(t) for col in y):
        y=list(zip(*y))
    if len(t)<10 or len(t)!=len(y) or any(len(row)!=4 for row in y):
        raise ValueError('Expected 4 scalar Outports sampled at >=10 times')
    if not all(map(math.isfinite,t)) or any(not all(map(math.isfinite,row)) for row in y):
        raise ValueError('nonfinite data')
    cutoff=t[-1]-.025
    if cutoff<t[0]: raise ValueError('short simulation')
    sums=[0.]*3
    for i in range(1,len(t)):
        a,b=t[i-1:i+1]
        if b<a: raise ValueError('time order')
        if b<=cutoff or b==a: continue
        dt=b-max(a,cutoff)
        v,w=y[i-1:i+1]
        for j,(p,q) in enumerate(zip([v[0],v[0]*v[1],v[2]*v[3]],[w[0],w[0]*w[1],w[2]*w[3]])):
            sums[j]+=dt*(q+.5*(p-q)*dt/(b-a))
    torque,mechanical,electric=[n/.025 for n in sums]
    if not 0<mechanical<=electric: raise ValueError('Expected motoring power; verify units, direction and settling')
    return torque,mechanical,electric,100*mechanical/electric

def scan(api,model):
    api.load(model.resolve(strict=True).as_posix())
    rows=[]
    for sign in (1,-1):
        for bias in (0,-2,2,-5,5,-10,10):
            variables=dict(bias_deg=bias,iq_ref=40*sign,rotor_rad_s=sign*24*math.tau*15/60)
            data=api.simulate(model.stem,dict(ModelVars=variables))
            rows.append([sign*15,bias,*summarize(data)])
    return rows

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('model',type=Path)
    parser.add_argument('--port',type=int,default=1080)
    args=parser.parse_args()
    with xmlrpc.client.ServerProxy(f'http://localhost:{args.port}') as rpc:
        rows=scan(rpc.plecs,args.model)
    folder=HERE.parent/'results'
    folder.mkdir(exist_ok=True)
    with (folder/'plecs.csv').open('w',newline='') as f:
        csv.writer(f).writerows([['output_rpm','bias_deg','rotor_Nm','mechanical_W','dc_W','drive_pct'],*rows])
