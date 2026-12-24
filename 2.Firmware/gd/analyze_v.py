import numpy as np,sys,json
from pathlib import Path
def calc(path):
 data=Path(path).read_bytes()
 if len(data)==1010 and path=='vsim.bin': data=data.replace(b'\r\n',b'\n')
 a=np.frombuffer(data,dtype=[('i','<f4',2),('n','<u4')])
 assert len(a)==84 and np.all(a['n'][:4]==300) and np.all(a['n'][4:]==35)
 x=a['i']/a['n'][:,None]
 dc=x[:4,0];r=.35/(dc[[0,3]].mean()-dc[[1,2]].mean())
 print('DC',dc,'Rs',r)
 assert .01<r<1
 ph=np.exp(-2j*np.pi*np.arange(20)/20)
 for k in range(4):
  y=x[4+k*20:24+k*20,k%2]
  f=y@ph/10
  z=(-.30j)*ph[2]/f
  l=1e-4*((z-r*.5*(1+ph[1]))/(1-ph[1])).real
  print(k,'Ipk',abs(f),'L uH',l*1e6,'Z',z,'Imean',y.mean())
if __name__=='__main__':calc(sys.argv[1])
