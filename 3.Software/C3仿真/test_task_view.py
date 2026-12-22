"""Run the C3 task PDO, Qt view and CSV exporter without a hardware connection."""
import csv
import os
import sys
import tempfile
from pathlib import Path
from types import SimpleNamespace
from simulator import Bench, HERE

os.environ['QT_QPA_PLATFORM']='offscreen'
sys.path.insert(0,str(HERE.parent/'电机测试软件'))
from app.communication.task_trace import TraceReader
from app.communication.drive_status import CALIBRATE, IDENTIFY, NAMES
from app.ui.parameters import ParameterPanel
from app.communication import sdo
from app.ui.task_window import TaskWindow, W, PHASES


def run():
    app = W.QApplication([])
    owner = W.QWidget()
    sent = []
    owner.parameters = ParameterPanel(lambda:SimpleNamespace(parameter=sent.append))
    owner.parameters.bind(1)
    owner.simulation = True
    bus = Bench()
    bus.step(50)
    for kind, code in enumerate((CALIBRATE, IDENTIFY), 1):
        window = owner.task_window = TaskWindow(owner, code)
        window.show()
        window.acknowledge(NAMES[code]+"请求已受理")
        assert not window.export.isEnabled()
        assert bus.command(code)
        reader = TraceReader(kind,1,code,0)
        peaks = [0.,0.]
        stages = set()
        for tick in range(1,30001):
            bus.step()
            now = tick/1000
            req = reader.query(now)
            if not req:
                continue
            reply = bus.frame(req.can_id, req.data)
            assert reply and reply.can_id==0x381 and reply.data[0]==2
            page = reader.accept(reply.data,now)
            if not page:
                continue
            window.consume(code,page)
            if reader.finished:
                print("completed ms",tick)
                break
            if page['op']==1:
                assert window.current.text() and page["dq"] is not None
                for i,v in enumerate(page["dq"]):
                    peaks[i]=max(peaks[i],abs(v))
                phase = window.phase_number.text()
                assert phase == f"{page['stage']+1}/{len(PHASES[kind-1])}"
                if phase not in stages:
                    stages.add(phase)
                    app.processEvents()
                    window.layout().activate()
                    assert window.current.width() >= window.current.sizeHint().width()
                    print(kind,phase,window.status.text(),window.current.text())
        assert reader.finished and window.result and max(peaks)>1,window.summary()
        assert not window.current.text() and window.export.isEnabled()
        app.processEvents()
        last = PHASES[kind-1][-1]
        assert window.phase_number.text()==f"{len(PHASES[kind-1])}/{len(PHASES[kind-1])}  {last}", window.phase_number.text()
        if kind==1:
            plot=window.dq_plot
            assert plot.y()<window.plot.y()<window.table.y()
            assert len(plot.times)>100 and all(a<b for a,b in zip(plot.times,plot.times[1:]))
            assert [max(map(abs,line)) for line in plot.series]==peaks
            print("PASS calibration dq", len(plot.times), plot.times[-1],window.phase_number.text())
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/'output.csv'
            window.save_csv(path, list(window.csv_rows()))
            with path.open(encoding='utf-8-sig',newline='') as stream:
                lines=list(csv.reader(stream))
            assert len(lines)-1 == reader.offset
            if kind==1:
                assert reader.offset==576 and not window.extra.text()
                assert lines[257][0]=='反扫' and lines[513][0]=='补偿'
            else:
                assert float(lines[-1][0])==reader.offset*.5
            print("PASS",kind,"CSV",reader.offset,"peaks",peaks)
        if kind == 2:
            from PySide6.QtTest import QTest
            bus.step(30)
            QTest.qWait(40)
            assert window.write.isEnabled()
            window.write.click()
            for i, value in enumerate(window.identified):
                assert len(sent)==i+1
                request = sent[i]
                assert request==sdo.write_request(0x2300+i,value)
                reply = bus.frame(0x601,request)
                assert reply.can_id==0x581 and reply.data[0]==0x60,reply
                owner.parameters.complete(request,reply.data)
                bus.step(5)
            assert len(sent)==4 and window.status.text()=="已写入 4/4"
            for i,value in enumerate(window.identified):
                req=sdo.read_request(0x2300+i)
                assert sdo.decode_response(req,bus.frame(0x601,req).data)==value
            window.write.click()
            owner.parameters.complete(sent[-1],None)
            assert len(sent)==5 and "0x2300" in window.status.text()
            owner.parameters.bind(2)
            assert not window.write.isEnabled()
            print("PASS sequential SDO, values, timeout, node switch")
        window.close()
        app.processEvents()
        bus.step(300)


if __name__=='__main__':
    run()
