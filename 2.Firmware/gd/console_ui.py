"""Feed real com_can.c trace pages into both C3 consoles without a CAN adapter."""
from pathlib import Path
import sys,os
os.environ['QT_QPA_PLATFORM']='offscreen'
sys.path.insert(0,str(Path(sys.argv[1]).resolve()))
from PySide6 import QtWidgets as W,QtCore
from app.communication.task_trace import TraceReader
from app.communication.drive_status import IDENTIFY,NAMES,fault_labels
from app.ui.task_window import TaskWindow
from app.communication import sdo
class Parent(W.QWidget):
    session_changed=QtCore.Signal()
    write_done=QtCore.Signal(bytes,bool)
    node=1
    simulation=True
    @property
    def parameters(self):return self
app=W.QApplication([])
p=Parent()
raw=Path(sys.argv[2]).read_bytes()
assert len(raw)%64==0
for dt in (40,5):
    dlg=TaskWindow(p,IDENTIFY)
    dlg.acknowledge(NAMES[IDENTIFY]+"请求已受理")
    r=TraceReader(2,1,IDENTIFY,0)
    for k in range(0,len(raw),64):
        data=bytearray(raw[k:k+64])
        data[15]=dt
        page=r.accept(data,k/64*.004+.02)
        assert page is not None,k
        dlg.consume(IDENTIFY,page)
    assert r.finished and dlg.result and len(dlg.plot.series[0])==640
    assert abs(dlg.identified[3]-.005)<.0002
    assert list(dlg.csv_rows())[-1][0]==640*dt/10
    dlg.enable_write()
    assert dlg.write.isEnabled()
    print('PASS',dlg.count.text(),dlg.extra.text())
assert all(k in sdo.ENTRIES for k in (0x211e,0x2118,0x2119,0x211a,0x211b))
assert len(fault_labels(0x00e01014,0))==6


if len(sys.argv)>3:
    from app.communication.iap import Transfer, Upgrade, HEADER, TAG, InstallCheck, validate
    from app.can_driver import Frame
    import zlib,struct
    image=Path(sys.argv[3]).read_bytes()
    t=Transfer(Upgrade(1,image))
    uploaded=bytearray()
    for i in range(len(image)//56+4):
        req=t.request(i)
        assert req.can_id==0x681
        code,tag,cmd,value=HEADER.unpack_from(req.data)
        assert tag==TAG
        if cmd==1: assert value==len(image)
        elif cmd==2:
            assert value==len(uploaded)
            uploaded.extend(req.data[8:8+min(56,len(image)-value)])
        else: assert cmd==3 and value==t.crc and uploaded==image
        t.accept(Frame(0x501,HEADER.pack(0x60,TAG,cmd,len(uploaded))))
        if t.done: break
    assert t.done
    verify=InstallCheck(t,0)
    for j,value in enumerate((0,len(image),t.crc)):
        verify.request(j+1)
        verify.accept(Frame(0x501,HEADER.pack(0x43,TAG,j,value)))
    assert verify.done and verify.percent==100
    for extra,sp in [(0,0x20008008),(56*1024,0x20008000)]:
        body=struct.pack("<I",sp)+image[4:-12]+bytes(extra)+image[-12:-4]
        try: validate(body+struct.pack("<I",zlib.crc32(body)))
        except ValueError: pass
        else: raise AssertionError("invalid GD image accepted")
    print("PASS GD image and simulated IAP ACK / install",len(image))
