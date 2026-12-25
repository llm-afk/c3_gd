from tkinter import Canvas
from collections import deque
from math import log
import numpy as np
from curves import COLORS

def ntc(raw,beta):
    if beta==3950 and raw>=4000:return None
    if 16<=raw<=4079:
        return 1/(1/298.15+log(raw/(4095-raw))/beta)-273.15

class Live(Canvas):
    def __init__(self,parent):
        super().__init__(parent,bg='white',highlightthickness=0,height=184)
        self.reset()
        self.bind('<Configure>',lambda e:self.paint())
    def reset(self):
        self.angle=[];self.samples=np.empty((0,4))
        self.temps=deque(maxlen=650)
        self.paint()
    def update_data(self,ts,m,d,part):
        self.temps.append((ts,ntc(m,3950),ntc(d,3900)))
        m=np.frombuffer(part,'<u2').reshape(-1,10)
        if len(m):
            vals=m[:,5:8].astype(float)*360/65536
            vals[(m[:,8,None]&[1,2,4])==0]=np.nan
            t=np.frombuffer(part,'<u4')[::5]/1e6
            self.samples=np.concatenate([self.samples,np.column_stack((t,vals))])[-30000:]
            # Render first/last and each lane's extrema per pixel, retaining gaps.
            n=len(self.samples)
            stride=max(1,n//max(300,self.winfo_width()//2))
            v=self.samples[:n//stride*stride,1:].reshape(-1,stride,3)
            left=np.arange(len(v))[:,None]*stride
            indices=np.unique(np.concatenate([left,left+stride-1,left+v.argmin(1),left+v.argmax(1)],axis=1))
            self.angle=[[None if a!=a else a for a in row] for row in self.samples[np.union1d(indices,[n-1])].tolist()]
        self.paint()
    def paint(self):
        self.delete('all')
        w=self.winfo_width()/2;h=self.winfo_height()
        if w<180 or h<108:return
        def label(x,y,s,c='#28475c',anchor='w'):
            self.create_text(x,y,text=s,anchor=anchor,font=('Microsoft YaHei',9),fill=c)
        for j,(data,names,colors,unit,span) in enumerate(((self.angle,'ABC',COLORS,'°',3),(self.temps,['电机','驱动板'],['#c25032','#246aaa'],'℃',60))):
            x0=j*w+47;x1=(j+1)*w-20;y0=49;y1=h-27
            label(j*w+14,20,['角度 10 kHz','温度'][j])
            for i,name in enumerate(names):
                val=data[-1][i+1] if data else None
                label(j*w+100+i*(w-108)/len(names),20,name+' '+('--' if val is None else f'{val:.1f}{unit}'),colors[i])
            lo,hi=0,360
            if j:
                vals=[v for row in data for v in row[1:] if v!=None]
                lo=min([20]+vals)//5*5
                hi=max(lo+15,(max([30]+vals)//5+1)*5)
            end=data[-1][0] if data else 0
            for k in range(4):
                y=y1-(y1-y0)*k/3
                self.create_line(x0,y,x1,y,fill='#dfebef')
                label(x0-5,y,f'{lo+(hi-lo)*k/3:.0f}',anchor='e')
                label(x0+(x1-x0)*k/3,y1+14,f'{(k-3)*span//3} s' if k<3 else '最新',anchor='center')
            for i in range(len(names)):
                pts=[];last=None
                def flush():
                    if len(pts)>=4:self.create_line(*pts,fill=colors[i],width=1.6)
                    pts.clear()
                for row in data:
                    t,v=row[0],row[i+1]
                    if t<end-span:continue
                    if v is None or (last and (t-last[0]>(.35 if j else .012) or (not j and abs(v-last[1])>180))):flush()
                    if v is None:continue
                    pts.extend((x1+(t-end)*(x1-x0)/span,y1-(v-lo)*(y1-y0)/(hi-lo)))
                    last=(t,v)
                flush()

