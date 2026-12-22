import unittest
import sys
from pathlib import Path
import tempfile
import csv
import numpy as np
from probe import records, RTT, normalize

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"电机测试软件"))
from app.communication.history import History


class LabTests(unittest.TestCase):
    def test_capture_epoch(self):
        h=History(4)
        data=np.arange(60).reshape(6,10)
        h.append(data[:2])
        first=h.page(limit=1)
        h.append(data[2:])
        page=h.page(first["stream"],1,2)
        self.assertEqual(page["overwritten"],1)
        self.assertEqual(page["rows"],data[2:4].tolist())
        self.assertEqual(h.page(page["stream"],4)["rows"],data[4:].tolist())
        h.reset()
        with self.assertRaises(ValueError):
            h.page(page["stream"],0)

    def test_rtt(self):
        def row(n,t):
            return RTT.pack(b"C3R1",n,t,0,0,*range(8))
        raw=b"abc"+row(0xffffffff,0xfffffff0)+row(1,24)+b"partial"
        data=list(records(raw))
        self.assertEqual(data[1]["device_us"],2000)
        self.assertEqual(data[1]["missing"],1)
        with self.assertRaises(ValueError):
            list(records(row(100,44)+row(1,0)))

    def test_hss(self):
        with tempfile.TemporaryDirectory() as tmp:
            src=Path(tmp)/"hss.csv"
            out=src.with_name("normal.csv")
            src.write_text("timestamp_us,iq\n5,0\n10,1\n15,2\n20,3\n")
            normalize(src,out,[10,10000,20,20010])
            with out.open() as f:
                rows=list(csv.DictReader(f))
            self.assertEqual(rows[0]["host_ns"],"")
            self.assertEqual(rows[2]["host_ns"],"15005")

class ReadBoundaryTests(unittest.TestCase):
    def test_hardware_requests_never_control(self):
        import json
        from types import SimpleNamespace
        from app.ui.simulation_control import SessionRequests
        from app.communication.sdo import read_request
        requests=[]
        class Pipe:
            readyRead=SimpleNamespace(disconnect=lambda:None)
            def canReadLine(self): return True
            def readLine(self): return json.dumps(message).encode()
        panel=SimpleNamespace(node=1, pending=None, scanning=False)
        def read(index):
            panel.pending=read_request(index)
            requests.append(index)
        panel.read_one=read
        w=SimpleNamespace(parameters=panel,simulation=False,online=True,switching=False,quitting=False,
                          retry_usb=False,iap=SimpleNamespace(active=False),busy=False,trace_mode=0,
                          worker=SimpleNamespace(closing=SimpleNamespace(is_set=lambda:False)))
        replies=[]
        service=SimpleNamespace(parent=lambda:w,reply=lambda c,**data:replies.append(data),
                                pending=None,timer=SimpleNamespace(start=lambda ms:None))
        for op in ("action","write","mit","bench","other"):
            message=dict(op=op,node=1,index=0x2002)
            SessionRequests.receive(service,Pipe())
            self.assertIn("error",replies[-1])
        self.assertFalse(requests)
        message=dict(op="read",node=1,index=0x2102)
        w.trace_mode=241
        SessionRequests.receive(service,Pipe())
        self.assertFalse(requests)
        w.trace_mode=0
        SessionRequests.receive(service,Pipe())
        self.assertEqual(requests,[0x2102])

    def test_hidden_interruption(self):
        from app.ui.parameters import ParameterPanel
        from app.communication.sdo import read_request
        from types import SimpleNamespace
        panel=SimpleNamespace(values={},pending=read_request(0x2504),finish_scan=lambda _:None)
        ParameterPanel.interrupt(panel)
        self.assertIsNone(panel.pending)
