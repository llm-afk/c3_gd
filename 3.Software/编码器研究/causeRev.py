from pathlib import Path
import numpy as np
root=Path(__file__).resolve().parent/'records'
scale=360/65536
def get(n):
 p=root/n
 m=np.fromfile(p/'raw.bin','<u2').reshape(-1,10)
 s=np.fromfile(p/'status.bin','<u4').reshape(-1,38).astype(int)
 k=np.flatnonzero(m[:,9]!=65535)
 return m,s,k
def deg(a):return np.unwrap(a.astype(float),period=65536)*scale
m,s,k=get('FixedB20rev_484')
j=k[-1]
print('last',j,len(m),m.view('<u4')[j,0], 'status',s[-1])
print('time | A B C | currents |flags')
for i in [*range(-500,-20,50),*range(-20,20),*range(20,min(300,len(m)-j),20)]:
 q=m[j+i]
 print(i,*(q[5:8]*scale).round(2),*q[2:4].view('<i2')/100,q[8])
print('last statuses',s[-6:,[1,2,3,11,12,13,14,15,16,17,18,19,29,37]])
print('last 5ms',np.percentile(m[j-50:j+1,2:4].view('<i2'),[0,50,100],axis=0)/100)
print('flags',np.unique(m[k,8],return_counts=True))
for name in ['FixedB10_242','FixedB20_242','FixedB30_242','FixedB20rev_484']:
 z,st,u=get(name)
 z=z[u];b=deg(z[:,6]);a=deg(z[:,5]);c=deg(z[:,7]);x=deg(z[:,4])/10
 lock=np.mean(b[2500:3000]);r=(b-x-lock+180)%360-180
 print(name, 'b steps',np.percentile(np.abs(np.diff(b)),[95,99,99.99,100]),'max abs residual',abs(r).max(),'C range',c.min(),c.max())
 if 'rev' in name:
  print('x, r, c',x[-1]%360,r[-1],r[-2],c[-1]%360,'rpm',(x[-1]-x[-11])*1000/6)
  for i in np.where(np.diff(np.floor((x-x[-1])/360)))[0].tolist()+[len(x)-1]:
   print(i,round(x[i]%360,2),round(a[i]%360,2),round(b[i]%360,2),round(c[i]%360,2),round(r[i],2))
 else:
  idx=np.where((z[:,5]<450)&(z[:,5]>220)&(abs((z[:,7].astype(float)-57735)*scale)<5))[0]
  print('same A C',len(idx),np.percentile(z[idx,6]*scale,[0,50,100]) if len(idx) else '')
