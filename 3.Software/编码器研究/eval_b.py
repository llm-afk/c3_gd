from pathlib import Path
import numpy as np,csv
root=Path(__file__).resolve().parent/'records'
out=Path(__file__).parent
L=121000
def load(name):
 p=root/name
 if not (p/'raw.bin').exists() or not (p/'status.bin').exists():raise FileNotFoundError(p)
 m=np.fromfile(p/'raw.bin','<u2').reshape(-1,10)
 m=m[m[:,9]!=65535]
 assert len(m)==347000 and np.all(m[:,8]==7) and np.all(np.diff(m.view('<u4')[:,0])==100)
 s=np.fromfile(p/'status.bin','<u4').reshape(-1,38)
 y=np.unwrap(m[:,6].astype(float),period=65536)*360/65536
 x=np.unwrap(m[:,4].astype(float),period=65536)*36/65536
 a=y[2500:3000]
 sl=slice(53000,-52000)
 y,x=y[sl],x[sl]
 z=np.mean(a)
 e=y-x-z
 e-=360*round(e.mean()/360)
 temps=1/(1/298.15+np.log(s[:,12:14]/(4095.-s[:,12:14]))/[3950,3900])-273.15
 print(name,'lock',round(z,3),'travel',round((y[-1]-y[0])/360,3),'DC',round(e.mean(),4),'temps',temps.max(0).round(1),'peak',s[:,37].max()/1000)
 return y%360,e,z,x
def peak(r):return np.max(abs(r.reshape(-1,1000)),1)
def stats(r):return np.percentile(peak(r),[50,95,100]).round(3)
def lut(d,n):
 y,e,z,x=d;k=np.rint(y[:L]*n/360).astype(int)%n
 t=np.bincount(k,weights=e[:L])/np.bincount(k)
 return t-t.mean()
def corr(y,t):return np.interp(y,np.arange(len(t))*360/len(t),t,period=360)
def residual(d,t,lock=True):
 y,e,z,x=d
 return (e-corr(y,t)+(corr(z,t) if lock else 0))[L:]
def spec(d):
 y,e,z,x=d
 return np.abs(np.fft.rfft(e[:L].reshape(-1,1000).mean(0)))*.002
names=['FixedB10_242','FixedB20_242','FixedB30_242']
D=[load(n) for n in names]
for d in D:
 a=spec(d);k=np.argsort(-a[1:])[:10]+1
 print('top',list(zip(k.tolist(),a[k].round(2).tolist())), 'max>32',a[33:].max().round(3))
 print('lock offset after table',corr(d[2],lut(d,256)), 'raw',stats(d[1][L:]),'256',stats(residual(d,lut(d,256))))

for n in (32,64,128,256,512,1024):
 for i,d in enumerate(D):
  t=lut(d,n)
  print(n,i,'minSlope',round(1-max(np.diff(np.r_[t,t[0]]))*n/360,2),stats(residual(d,t)))
for i,d in enumerate(D):
 y,e,z,x=d;t=lut(d,256);r=residual(d,t);a=peak(r);k=np.argsort(-a)[:8]
 print('hot',k, 'phase',np.round(k%30.25,2))
 f=abs(np.fft.rfft(r-r.mean()))*2/L;ids=np.argsort(-f)[:12];print('sp',[(round(float(j/121),3),round(float(f[j]),3)) for j in ids])
 print('transfer', [stats(residual(d,lut(src,256))) for src in D])
def multi(d,n,h,ratio=30.25):
 y,e,z,x=d
 b=(x+e)/ratio%360
 i=np.rint(y[:L]*n/360).astype(int)%n+n*(np.rint(b[:L]*h/360).astype(int)%h)
 t=(np.bincount(i,weights=e[:L])/np.bincount(i)).reshape(h,n)
 def lin(v,l):
  f=v*l/360;k=np.floor(f).astype(int)
  return [(k%l,1-(f-k)),((k+1)%l,f-k)]
 def get(y,b):return sum(t[j,i]*a*g for i,a in lin(y,n) for j,g in lin(b,h))
 return e[L:]-get(y[L:],b[L:])+get(np.array(z),np.array(0.))
for n,h in [(128,8),(128,16),(128,32),(256,16)]:
 print(n,h,[stats(multi(d,n,h)) for d in D])
for d in D:
 z=d[2]
 print('z',z, 'peaks at zero',[corr(z,lut(u,256)) for u in D])
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
plt.rcParams.update({'font.family':'Microsoft YaHei','axes.unicode_minus':False,'text.color':'#17384b','axes.labelcolor':'#17384b','xtick.color':'#415f74','ytick.color':'#415f74','axes.spines.top':False,'axes.spines.right':False,'axes.edgecolor':'#afc1cd'})
fig,axes=plt.subplots(3,1,figsize=(11,9),layout='constrained')
fig.suptitle('B  /  芯片补偿开启后   ·   驱动器软件校准回放',fontsize=16,fontweight='bold')
colors=['#03857e','#d46627','#7953b1']
with (out/'scores.csv').open('w',newline='',encoding='utf-8-sig') as f:
 w=csv.writer(f);w.writerow(['Id_A','方法','单圈绝对峰值中位数_deg','P95_deg','最坏_deg'])
 for i,(d,col) in enumerate(zip(D,colors)):
  y,e,z,x=d;amp=(i+1)*10
  w.writerow([amp,'B',*stats(e[L:])])
  for n in (32,64,128,256,512,1024):
   t=lut(d,n)
   w.writerow([amp,f'LUT{n}',*stats(residual(d,t))])
  vals=[]
  for h in [1,16]:
   a=np.fromfile(out/f'v_{amp}_{h}.bin','<u2').astype(float)*360/65536
   r=(a-x[L:]+180)%360-180
   ref=multi(d,128,16) if h==16 else residual(d,lut(d,128))
   print('C',amp,h,stats(r),np.percentile(abs(r-ref),[95,100]))
   vals.append(r)
   w.writerow([amp,f'C 128x{h}',*stats(r)])
  axes[0].plot(np.arange(1,41),spec(d)[1:41],'.-',color=col,label=f'{amp} A',lw=1.4)
  a=abs(np.fft.rfft(vals[0]))*2/L
  axes[1].plot(np.arange(220,266)/121,a[220:266],'.-',lw=1.3,color=col,label=f'{amp} A')
  if amp==10:
   for r,c,nm in zip([e[L:],*vals],['#7795ac','#d46627','#03857e'],['仅芯片','128 点表','128 × 16 表']):
    axes[2].plot(np.arange(1,122),peak(r),lw=1.6,color=c,label=f'{nm}   最坏 {peak(r).max():.2f}°')
for j in [-1,1]:axes[1].axvline(2+j/30.25,ls='--',color='#527285',lw=.9)
for ax,t,xlab,ylab in zip(axes,['各档前 121 圈  ·  同步平均误差的机械阶次谱','后 121 圈  ·  一维表补偿后的二阶附近频谱，虚线为 2 ± 1/30.25','10 A  ·  后 121 圈逐拍验证，参考为强拖电角度折算的机械角'],['机械阶次','机械阶次','验证圈序号'],['幅值 (°)','幅值 (°)','每圈峰值 (°)']):
 ax.set_title(t,loc='left',fontsize=11)
 ax.set(xlabel=xlab,ylabel=ylab,ylim=(0,None));ax.margins(x=.01);ax.grid(alpha=.22);ax.legend(ncol=3,loc='upper right',fontsize=9)
axes[2].set_ylim(0,12)
fig.savefig(out/'B-compare.png',dpi=140)

