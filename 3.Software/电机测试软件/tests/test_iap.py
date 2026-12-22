"""No USB. Exercise file validation, status gating, CAN worker and Qt progress."""
from pathlib import Path
import struct
import tempfile
import unittest
import zlib

from app.can_driver import Frame
from app.communication.iap import InstallCheck, McTransfer, Transfer, Upgrade, validate
from tests import test_panels, test_sdo_link


def package():
    body = struct.pack("<II", 0x20001000, 0x08016009) + bytes(77) + b"C3APP001"
    return body + struct.pack("<I", zlib.crc32(body))


class IapTests(unittest.TestCase):
    def test_guards(self):
        for bad in (b"", package()[:-1], package()[:-1]+bytes([package()[-1]^1])):
            with self.assertRaises(ValueError):
                validate(bad)
    def test_device_decides_standstill(self):
        t = Transfer(Upgrade(1, package()))
        self.assertEqual(t.request(0),Frame(0x681,struct.pack("<BHBI",0x23,0x1f50,1,len(package()))))
        t.accept(Frame(0x502,struct.pack("<BHBI",0x60,0x1f50,1,0)))
        self.assertEqual(t.cmd,1)
        with self.assertRaises(ValueError):
            t.accept(Frame(0x501,struct.pack("<BHBI",0x80,0x1f50,1,0)))

    def test_install_mismatch(self):
        check = InstallCheck(Transfer(Upgrade(1,package())),0)
        for field,value in ((0,2),(0,0),(1,len(package()))):
            self.assertEqual(check.request(1).data[3],field)
            check.accept(Frame(0x501,struct.pack("<BHBI",0x43,0x1f50,field,value)))
        check.request(2)
        with self.assertRaises(ValueError):
            check.accept(Frame(0x501,struct.pack("<BHBI",0x43,0x1f50,2,0)))
        self.assertFalse(check.done)
        self.assertEqual(check.percent,99)

    def test_confirmed_offset(self):
        t = Transfer(Upgrade(1, package()))
        for reply in (
                      Frame(0x501, struct.pack("<BHBI",0x60,0x1f50,1,0)),):
            t.request(1)
            t.accept(reply)
        t.request(1)
        with self.assertRaises(ValueError):
            t.accept(Frame(0x501, struct.pack("<BHBI",0x60,0x1f50,2,55)))
        self.assertEqual(t.offset, 0)

    def test_worker(self):
        case = test_sdo_link.ParameterLinkTests()
        self.addCleanup(case.doCleanups)
        data = package()
        start, end = bytes.fromhex("dddddddd"), bytes.fromhex("ffffffff")
        blocks = [data[i:i+8].ljust(8,b"\xff") for i in range(0,len(data),8)]
        replies = [start, *([b""] * len(blocks)), end]
        case.start(*([Frame(0x681,p)] for p in replies))
        case.link.upgrade(1,data)
        for i in range(1,len(blocks)+1):
            self.assertEqual(case.event("iap"), min(99,i*800//len(data)))
        self.assertEqual(case.event("iap_done"),(100,"升级成功！"))
        sent = [case.bus.tx.get(timeout=2)[0] for _ in range(len(replies))]
        self.assertTrue(all(a.can_id == 0x681 for a in sent))
        self.assertEqual([a.data for a in sent], [start,*blocks,end])

    def test_mc_ack(self):
        tx = McTransfer(Upgrade(127,package()))
        self.assertEqual(tx.request(1).can_id,0x6ff)
        tx.accept(Frame(0x681,tx.START))
        tx.accept(Frame(0x6ff,b""))
        self.assertEqual(tx.cmd,1)
        tx.accept(Frame(0x6ff,tx.START))
        tx.request(2)
        tx.accept(Frame(0x6ff,tx.END))
        self.assertEqual(tx.offset,0)
        with self.assertRaises(ValueError):
            tx.accept(Frame(0x6ff,bytes(4)))

    def test_drop(self):
        from PySide6.QtCore import QPoint, QPointF, Qt, QMimeData, QUrl
        from PySide6.QtGui import QDragEnterEvent, QDropEvent
        from PySide6.QtWidgets import QApplication
        case = test_panels.PanelTests()
        case.setUpClass()
        case.setUp()
        self.addCleanup(case.tearDown)
        case.switch(3)
        panel = case.win.iap
        case.event("open",(1,(1000000,4000000,.85,.8)))
        def drop(*urls):
            data = QMimeData()
            data.setUrls(list(urls))
            args = Qt.CopyAction, data, Qt.LeftButton, Qt.NoModifier
            pos = panel.file.mapTo(panel, QPoint(10,10))
            enter = QDragEnterEvent(pos, *args)
            QApplication.sendEvent(panel, enter)
            if not enter.isAccepted():
                return False
            event = QDropEvent(QPointF(pos), *args)
            QApplication.sendEvent(panel, event)
            return event.isAccepted()
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp)/"固件.BIN"
            path.write_bytes(package())
            url = QUrl.fromLocalFile(str(path))
            self.assertFalse(drop(url,url))
            self.assertFalse(drop(QUrl("https://example.org/a.bin")))
            self.assertTrue(drop(url))
            self.assertTrue(panel.start.isEnabled())
            self.assertTrue(panel.note.isHidden())
            path.write_bytes(b"bad")
            self.assertTrue(drop(url))
            self.assertFalse(panel.start.isEnabled())
            self.assertFalse(panel.note.isHidden())
            case.link.upgrade.assert_not_called()
            path.write_bytes(package())
            self.assertTrue(drop(url))
            panel.start.click()
            self.assertFalse(drop(url))
            case.link.upgrade.assert_called_once_with(1, package())
            panel.finish(100,"升级成功！")

    def test_panel(self):
        case = test_panels.PanelTests()
        case.setUpClass()
        case.setUp()
        self.addCleanup(case.tearDown)
        case.switch(3)
        panel = case.win.iap
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp)/"app.bin"
            path.write_bytes(package())
            panel.load(path)
        self.assertFalse(panel.start.isEnabled())
        case.event("open",(1,(1000000,4000000,.85,.8)))
        panel.start.click()
        case.link.upgrade.assert_called_once_with(1, package())
        case.event("iap",43)
        self.assertEqual(panel.bar.value(),43)
        self.assertFalse(panel.choose.isEnabled())
        case.event("iap_done",(100,"升级成功！"))
        self.assertEqual(panel.bar.value(),100)
        self.assertEqual(panel.percent.text(),"100%")
        self.assertTrue(panel.start.isEnabled())
        panel.start.click()
        self.assertEqual(panel.percent.text(),"0%")
        self.assertEqual(case.link.upgrade.call_count,2)
        panel.finish(100,"升级成功！")
        self.assertTrue(panel.choose.isEnabled())
