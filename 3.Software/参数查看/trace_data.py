from pathlib import Path
import numpy as np
from transport import decode, diagnostics, SIZE, HZ, LABELS

def envelope(t,y,pixels):
    # Preserve chronological order, every local bucket extreme and every gap.
    stride=max(1,len(y)//max(1,int(pixels)))
    if stride<5:return t,y
    blocks=len(y)//stride
    v=y[:blocks*stride].reshape(blocks,stride)
    good=np.isfinite(v)
    if not good.all():
        # A gap splits the bucket. Include both extrema on either side.
        ids=np.flatnonzero(np.isfinite(y))
        if not len(ids):return t[[0,-1]],y[[0,-1]]
        new=np.r_[True,(np.diff(ids)>1)|(np.diff(ids//stride)!=0)]
        starts=np.flatnonzero(new)
        lengths=np.diff(np.r_[starts,len(ids)])
        z=y[ids]
        chosen=new.copy()
        chosen[starts+lengths-1]=True
        for fn in (np.minimum,np.maximum):
            hit=z==np.repeat(fn.reduceat(z,starts),lengths)
            chosen[np.minimum.reduceat(np.where(hit,np.arange(len(ids)),len(ids)),starts)]=True
        edge=np.flatnonzero(np.diff(np.isfinite(y)))
        idx=np.unique(np.r_[0,ids[chosen],edge,edge+1,len(y)-1])
        return t[idx],y[idx]
    if good.all():
        lo=v.argmin(1);hi=v.argmax(1)
    else:
        lo=np.where(good,v,np.inf).argmin(1)
        hi=np.where(good,v,-np.inf).argmax(1)
    base=np.arange(blocks)*stride
    idx=np.column_stack((base,base+lo,base+hi,base+stride-1))
    idx.sort(axis=1)
    idx=np.r_[idx.ravel(),np.arange(blocks*stride,len(y))]
    if not good.all():
        edge=np.flatnonzero(np.diff(np.isfinite(y)))
        idx=np.unique(np.r_[idx,edge,edge+1])
    return t[idx],y[idx]

class Recording:
    def __init__(self,path):
        self.path=Path(path)
        self.n=self.lost=self.offset=0
        self.prev=None
        self.last=0
    def refresh(self):
        if not self.path.exists():return
        with self.path.open('rb') as f:
            f.seek(self.n*SIZE)
            size=self.path.stat().st_size//SIZE-self.n
            while size>0:
                chunk=min(size,100000)
                seq,_=decode(f.read(chunk*SIZE))
                if self.prev is None:self.offset=int(seq[0])
                else:self.lost+=((int(seq[0])-self.prev)&0xffffffff)-1
                self.lost+=int(np.diff(seq).sum())-len(seq)+1
                self.prev=int(seq[-1]);self.n+=len(seq);size-=len(seq)
        self.last=max(0,(self.n+self.lost-1)/HZ)
    def window(self,end,span,limit=None):
        # Seek by monotone extended sequence. Sessions beyond one counter wrap
        # still work for the live tail (the sequence is relative to end).
        count=min(limit or self.n,self.n)
        if not count:return np.empty(0),np.empty((0,14))
        with self.path.open('rb') as f:
            a=max(0,count-int(span*HZ)-3)
            f.seek(a*SIZE)
            data=f.read((count-a)*SIZE)
        seq,y=decode(data)
        y=np.column_stack((y,diagnostics(data)))
        ticks=np.r_[0,np.cumsum(np.diff(seq),dtype=np.int64)]
        t=end+(ticks-ticks[-1])/HZ
        valid=t>=end-span-1e-8
        t=t[valid];y=y[valid]
        gap=np.flatnonzero(np.diff(t)>1.5/HZ)+1
        if len(gap):
            t=np.insert(t,gap,t[gap]-1/HZ)
            y=np.insert(y,gap,np.nan,axis=0)
        return t,y
    def export(self,path):
        with self.path.open('rb') as f,Path(path).open('x',encoding='utf-8-sig') as out:
            out.write('time_s,seq,'+','.join(LABELS+['A_status','B_status','C_status','motor_adc','board_adc'])+'\n')
            prev=None;last=0;left=self.n
            while left:
                block=f.read(min(left,25000)*SIZE)
                seq,y=decode(block)
                if prev is not None:last+=(int(seq[0])-prev)&0xffffffff
                ticks=last+np.r_[0,np.cumsum(np.diff(seq),dtype=np.int64)]
                np.savetxt(out,np.column_stack((ticks/HZ,seq,y,diagnostics(block))),delimiter=',',fmt=['%.4f','%u']+['%.9g']*9+['%d']*5)
                prev=int(seq[-1]);last=int(ticks[-1]);left-=len(seq)

