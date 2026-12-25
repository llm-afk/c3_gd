"""Single-lane relative error for the fixture's 10 pole pairs and 100 Hz command."""
import numpy as np
from .station import rows
COLORS=['#008682','#d76824','#7355bd']
PERIOD=1000
START=53000
POST=160000

ORDERS=np.arange(1,61)
TURN_HZ=10000/PERIOD

from collections import deque
WINDOW=50
HZ=np.fft.rfftfreq(WINDOW*PERIOD,1/10000)[1:3001]
HANN=np.hanning(WINDOW*PERIOD+1)[:-1]

def complete_errors(err,valid):
    if valid.all():return err
    return np.interp(np.arange(PERIOD),np.flatnonzero(valid),err,period=PERIOD)

def order_spectrum(err,valid):
    err=complete_errors(err,valid)
    return np.abs(np.fft.rfft(err-err.mean())[ORDERS])*(2/PERIOD)

class RollingFFT:
    def __init__(self):
        self.parts=deque(maxlen=WINDOW)
        self.previous=None
    def add(self,tick,stage,err,valid):
        if self.previous!=(tick,stage):
            self.parts.clear()
        self.previous=(tick+PERIOD*100,stage)
        self.parts.append(complete_errors(err,valid))
        if len(self.parts)<WINDOW:return None
        y=np.concatenate(self.parts)
        return np.abs(np.fft.rfft((y-y.mean())*HANN)[1:len(HZ)+1])*(2/HANN.sum())

class Spectrum:
    def __init__(self,ax,lane=1,compact=False):
        self.compact=compact
        self.ax=ax
        ax.set(xlim=(0,600),ylim=(0,1),xticks=np.arange(0,601,100 if compact else 50),ylabel='幅值 (°)')
        ax.set_title('AB'[lane]+(' 频谱 (Hz)' if compact else ' 误差频谱   ·   频率 (Hz)   /   5 秒 · 0.2 Hz'),loc='left',fontsize=9 if compact else 10,color='#17384b')
        self.info=ax.set_title('等待连续 50 圈',loc='right',fontsize=9,color='#a84c16')
        self.reference,=ax.plot([],[],color='#7292aa',lw=1.6,label='校准前')
        self.line,=ax.plot([],[],color=COLORS[lane],lw=1.45,label='当前')
        ax.legend(loc='upper right',ncol=2,frameon=False,fontsize=9,borderaxespad=.25)
        self.dots,=ax.plot([],[],'o',color=COLORS[lane],ms=4)

    def update(self,amps,baseline=None):
        self.reference.set_data(*((HZ,baseline) if baseline is not None else ([],[])))
        peak=max(0 if baseline is None else baseline.max(),0 if amps is None else amps.max())
        self.ax.set_ylim(0,max(.1,np.ceil(peak*11)/10))
        if amps is None:
            self.info.set_text('等待连续 50 圈')
            self.line.set_data([],[])
            self.dots.set_data([],[])
            return
        self.line.set_data(HZ,amps)
        peaks=np.flatnonzero((amps>=.005)&(amps>np.r_[0,amps[:-1]])&(amps>=np.r_[amps[1:],0]))
        top=peaks[np.argsort(-amps[peaks])[:3]]
        self.dots.set_data(HZ[top],amps[top])
        if self.compact:
            self.info.set_fontsize(8)
            self.info.set_text('   '.join(f'{HZ[i]/TURN_HZ:g}阶 {amps[i]:.2f}°' for i in top) or '各频点 < 0.005°')
            return
        self.info.set_text('     '.join(f'{HZ[i]/TURN_HZ:g}阶  {HZ[i]:g} Hz  {amps[i]:.2f}°' for i in top) or '各频点 < 0.005°')


def mark_request(ax,history):
    item=next((it for it in history if it[1]=='校准'),None)
    if item is None:return False
    sec=(item[0]-history[0][0])/1e6
    ax.axvline(sec,ls='--',color=COLORS[1],lw=1.1)
    ax.annotate('校准请求',xy=(sec,.04),xycoords=('data','axes fraction'),
                xytext=(-4,0),textcoords='offset points',ha='right',color='#a84c16',fontsize=8)
    return True

class Turns:
    def __init__(self,lane=1):
        self.lane=lane
        self.name='AB'[lane]
        self.pending=bytearray()
        self.n=0
        self.drive_ma=0
        self.origin=None
        self.direction=None
        self.end=None
        self.latest=None
        self.base=None
        self.base_spectrum=None
        self.history=[]
        self.spectra=[]
        self.rolling=RollingFFT()
        self.dense=[]
        self.last=None
        self.skipped=0

    def feed(self,part):
        m=rows(part)
        active=m[m[:,9]!=65535]
        if not len(active):return
        ticks=active.copy().view('<u4')[:,0]
        if (self.last is not None and int(ticks[0])-self.last!=100) or np.any(np.diff(ticks)!=100):
            raise ValueError('快环时间戳不连续')
        self.last=int(ticks[-1])
        if self.end is None:
            post=np.flatnonzero(active[:,8]&64)
            if len(post):self.end=self.n+int(post[0])+POST
        stop=min(len(active),self.end-self.n) if self.end is not None else len(active)
        first=max(0,START-self.n)
        self.n+=len(active)
        if stop<=first:return
        self.pending.extend(active[first:stop].tobytes())
        while len(self.pending)>=PERIOD*20:
            self.turn(rows(bytes(self.pending[:PERIOD*20])))
            del self.pending[:PERIOD*20]

    def turn(self,m):
        self.drive_ma=max(self.drive_ma,int(m[:,9].max()))
        flags=m[:,8]
        valid=(flags&(1<<self.lane))!=0
        if valid.sum()<PERIOD-10:
            self.skipped+=1;return
        x=np.unwrap(m[:,4].astype(float),period=65536)*36/65536
        y=m[:,5+self.lane].astype(float)*360/65536
        if abs(x[-1]-x[0]-360*(PERIOD-1)/PERIOD)>.03:
            self.skipped+=1;return
        if self.origin is None:
            self.direction=np.sign(np.diff(np.unwrap(y[valid],period=360)).sum())
            if not self.direction:return
            # Fixed baseline, interpolated encoder zero relative to the first command turn.
            j=np.flatnonzero((np.diff(y)*self.direction < -180)&valid[1:]&valid[:-1])
            if not len(j):return
            k=j[0];a,b=(y[k]-360,y[k+1]) if self.direction>0 else (y[k],y[k+1]-360)
            self.origin=x[k]-x[0]-a*(x[k+1]-x[k])/(b-a)
        # 10 complete electrical periods per turn. Carry quantization drift between turns.
        if not hasattr(self,'phase0'):self.phase0=x[0]
        drift=(x[0]-self.phase0+18)%36-18
        phase=((x[valid]-x[0]+drift-self.origin)*self.direction)%360
        err=(y[valid]-phase+180)%360-180
        bins=phase.astype(int)
        count=np.bincount(bins,minlength=360)
        curve=np.bincount(bins,weights=err,minlength=360)/np.maximum(count,1)
        curve[count==0]=np.nan
        phase_name='验证' if np.all(flags&64) else '校准' if np.any(flags&32) else '基线'
        item=(int(m.copy().view('<u4')[0,0]),phase_name,float(abs(err).max()),float(np.ptp(err)),curve)
        self.spectra.append(order_spectrum(err,valid))
        # A transition can occur inside one mechanical turn. Never mix stages in an FFT.
        if np.any((flags & 96)!=(flags[0] & 96)):
            self.rolling=RollingFFT()
            self.dense.append(None)
        else:
            self.dense.append(self.rolling.add(item[0],phase_name,err,valid))
        self.history.append(item)
        self.latest=item
        if phase_name=='基线':
            self.base=item
            if self.dense[-1] is not None:self.base_spectrum=self.dense[-1]

    def save(self,path):
        if not self.history:return
        import csv
        with (path/f'{self.name}-summary.csv').open('w',newline='',encoding='utf-8-sig') as out:
            table=csv.writer(out)
            table.writerow(['阶段','完整圈数','末段圈数','末段单圈峰值中位数_deg','末段最大值_deg','全段最大值_deg'])
            for phase in ['基线','校准','验证']:
                v=[row[2] for row in self.history if row[1]==phase]
                if v:table.writerow([phase,len(v),len(v[-50:]),round(float(np.median(v[-50:])),4),round(max(v[-50:]),4),round(max(v),4)])
        with (path/f'{self.name}-spectrum.csv').open('w',newline='',encoding='utf-8-sig') as f:
            w=csv.writer(f)
            w.writerow(['tick_us','阶段']+[f'{i}阶_{i*TURN_HZ:.0f}Hz_deg' for i in ORDERS])
            for item,amps in zip(self.history,self.spectra):
                w.writerow([item[0],item[1],*np.round(amps,6)])
        with (path/f'{self.name}-spectrum-0.2Hz.csv').open('w',newline='',encoding='utf-8-sig') as f:
            w=csv.writer(f)
            w.writerow(['window_end_us','阶段']+[f'{i:g}Hz_deg' for i in HZ])
            for item,amps in zip(self.history,self.dense):
                if amps is not None:
                    f.write(f'{item[0]+PERIOD*100},{item[1]},'+(','.join(['%.6f']*len(amps)) % tuple(amps))+'\n')
        with (path/f'{self.name}-turns.csv').open('w',newline='',encoding='utf-8-sig') as f:
            w=csv.writer(f)
            w.writerow(['tick_us','阶段','峰值_deg','峰峰值_deg']+[f'{i}°' for i in range(360)])
            for t,p,a,b,y in self.history:w.writerow([t,p,a,b,*np.round(y,4)])
        from matplotlib.figure import Figure
        from matplotlib import rcParams
        rcParams['font.family']='Microsoft YaHei'
        fig=Figure(figsize=(11,8),layout='constrained')
        a,mid,b=fig.subplots(3)
        Spectrum(mid,self.lane).update(self.dense[-1],self.base_spectrum)
        for item,c in [(self.base,'#647f90'),(self.latest,COLORS[self.lane])]:
            if item is not None:
                a.plot(np.arange(360)+.5,item[-1],color=c,label=f'{item[1]}   {item[2]:.2f}°')
        a.set(xlim=(0,360),ylabel=self.name+' 相对误差 (°)',xlabel='参考机械角 (°)',title=f'{self.name} / U{2-self.lane}    {self.drive_ma/1000:g} A    600 rpm    相对强拖指令')
        a.legend()
        b.plot([(it[0]-self.history[0][0])/1e6 for it in self.history],[it[2] for it in self.history],color=COLORS[1])
        mark_request(b,self.history)
        b.set(xlabel='匀速段时间 (s)',ylabel='单圈最大绝对误差 (°)')
        for ax in [a,mid,b]:ax.grid(alpha=.2)
        fig.savefig(path/'compare.png',dpi=140)
