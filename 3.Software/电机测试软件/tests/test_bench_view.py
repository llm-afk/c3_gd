"""Offline contract tests. Never use the live shared memory name."""
import unittest
import uuid
import runpy
from pathlib import Path
from app.communication.bench_view import bench_snapshot

PLATFORM=Path.home()/"Desktop/电机测试平台/src/snapshot_feed.py"


@unittest.skipUnless(PLATFORM.exists(),"bench SDK not installed")
class BenchViewTests(unittest.TestCase):
    def setUp(self):
        self.name="test_"+uuid.uuid4().hex
        self.feed=runpy.run_path(str(PLATFORM))["Feed"]({"500":"COM16","50":"COM18"},self.name)
        self.addCleanup(self.feed.close)
        self.send(0,"ssh")

    def send(self,ms,key,**values):
        t=1_000_000_000+ms*1_000_000
        self.feed.observe(key,dict(ipc_ns=t+7000,**values),t)

    def route(self,ms,ch):
        self.send(ms,"fl",identity="WH-FREELINK-10",ready=True,channel=ch)

    def view(self,ms):
        return bench_snapshot(False,now=1_000_000_000+ms*1_000_000,name=self.name)

    def test_transition_and_freshness(self):
        self.route(10,2)
        self.send(120,"wh",torque_raw=99)
        self.assertIsNone(self.view(125)["bench"])
        self.route(510,2)
        self.assertIsNone(self.view(520)["meter"])
        self.send(550,"COM16",counts=100,rpm=4)
        self.send(610,"wh",torque_raw=.5,counter=1)
        self.assertEqual(self.view(620)["encoder"]["rpm"],4)
        self.assertEqual(self.view(620)["meter"]["torque_raw"],.5)
        self.assertNotIn("torque_nm",self.view(620)["meter"])
        self.route(810,1)
        self.assertIsNone(self.view(820)["meter"])
        self.route(1310,1)
        self.assertEqual(self.view(1320)["bench"],"50")
        self.assertIsNone(self.view(1320)["encoder"])
        self.send(1330,"COM18",counts=89,rpm=-2)
        self.send(1450,"wh",torque_raw=1)
        self.assertEqual(self.view(1460)["encoder"]["rpm"],-2)
        self.send(1470,"wh",error="timeout")
        self.assertIsNone(self.view(1480)["meter"])
        self.assertIsNone(self.view(2200)["bench"])

    def test_heartbeat_and_torn_frame(self):
        self.route(100,2)
        self.route(600,2)
        self.assertIsNone(bench_snapshot(True,None,name=self.name)["bench"])
        self.send(3500,"500",speed_rpm=9)
        self.assertIsNone(self.view(3501)["drive"])
        self.send(3700,"ssh")
        self.assertIsNone(self.view(3701)["bench"])
        self.route(3800,2)
        self.route(4300,2)
        self.assertEqual(self.view(4301)["bench"],"500")
        self.feed.memory.buf[10]^=1
        self.assertIsNone(self.view(4301)["bench"])
        self.feed.close()
        self.assertIsNone(self.view(4301)["bench"])
