"""Offline SDO replay. Never opens transport."""
from tempfile import TemporaryDirectory
from pathlib import Path
from if_bench import acquire,check,export
from sweep_csv import ROW

class Mock:
    def __init__(self):
        self.d={0x2040:1,0x262c:10000,0x262a:0x47440106,0x2613:3,0x2601:0x506,0x2628:10000,
                0x260c:2050,0x260d:2050,0x2504:4096,0x2505:4096}
        self.cmd=[]
    def io(self,i,v=None):
        d=self.d
        if v is None:
            if i==0x2600:d[i]=d.get(i,0)+100
            return d.get(i,0)
        if i!=0x2624:d[i]=v;return
        self.cmd.append(v)
        if v in (0x41524d31,0x49444131):d[i]=1
        elif v in (0x46574431,0x52455631,0x49444631):
            d[i]=3;d[0x262b]=1;d[0x2629]=1
        elif v==0x50494e47:
            d[i]=4;d[0x262b]=0;d[0x2625]=2
        elif not v:d[i]=5;d[0x262b]=0

def test():
    import contextlib, io
    m=Mock()
    m.d.update({0x2624:6,0x262b:0,0x2625:0,0x2614:16})
    with contextlib.redirect_stdout(io.StringIO()) as log:
        try: export(m.io,None)
        except RuntimeError as exc: assert '没有可导出' in str(exc)
        else: raise AssertionError
    assert "POEN 置位读回失败" in log.getvalue() and not m.cmd
    for dr in ['forward','reverse']:
        m=Mock()
        check(m.io,1)
        assert not m.cmd
        acquire(m.io,[250,2000,1000,1000],dr,0)
        assert m.cmd==[0x41524d31,0x46574431 if dr=='forward' else 0x52455631,0x50494e47]
        data=b''.join(ROW.pack(k,0,k,0,0,b,800,6,3300,50,-50,0,250)
                      for k,b in [(0,65534),(100,2)])
        for j in range(16):m.d[0x2700+j]=int.from_bytes(data[j*4:j*4+4],'little')
        with TemporaryDirectory() as tmp:
            export(m.io,Path(tmp)/'trace.csv')
    m=Mock()
    m.d[0x262a]=0x49444433
    check(m.io,1,image=0x49444433)
    acquire(m.io,[4000,1000,50000,1000],'forward',0,drag=True)
    assert m.cmd==[0x49444131,0x49444631,0x50494e47]
    import struct,csv
    row=struct.pack('<I4h6H3hH',0,400,-25,450,-52,0,0,100,200,6,3300,410,-205,-205,4000)
    m.d[0x2625]=1
    for j in range(8):m.d[0x2700+j]=int.from_bytes(row[j*4:j*4+4],'little')
    with TemporaryDirectory() as tmp:
        path=Path(tmp)/'id.csv'
        export(m.io,path,drag=True)
        with path.open(encoding='utf-8-sig') as f:
            rec=next(csv.DictReader(f))
            assert [float(rec[x]) for x in ('Id_A','Iq_A','Uq_V','B_raw','Ia_A','Id_ref_A')]==[4,-.25,-.052,100,4.1,4]
    m=Mock()
    def loss(i,v=None):
        if v==0x50494e47:raise TimeoutError()
        return m.io(i,v)
    try:acquire(loss,[250,2000,1000,1000],'forward',0)
    except TimeoutError:assert m.cmd[-1]==0 and m.d[0x262b]==0
    else:raise AssertionError
    print('PASS offline IF replay')
if __name__=='__main__':test()
