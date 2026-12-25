"""No probe libraries, USB devices or motor required."""
import sys
import unittest
from unittest.mock import Mock, patch, call
from PySide6.QtWidgets import QApplication
from app.communication.drive_status import ZERO, CALIBRATE, IDENTIFY, DISABLE
from app.communication import sdo


class CanOnlyTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def test_can_without_probe_modules(self):
        missing = dict.fromkeys(("pylink", "app.gd_flash", "app.ui.flash", "app.ui.wave_page"))
        with patch.dict(sys.modules, missing):
            from app.ui.window import Window
            w = Window(auto=False)
            w.timer.stop()
            link = Mock()
            link.closing.is_set.return_value = False
            link.supervise.return_value = None
            link.samples.read.return_value = None
            w.link_factory = Mock(return_value=link)
            try:
                w.toggle()
                link.start.assert_called_once()
                link.drain_events.return_value = [("open", (1, (1000000, 4000000, .85, .8)))]
                w.poll()
                w.bar.tabs.setCurrentIndex(1)
                w.parameters.read_one(0x2040)
                link.parameter.assert_called_once_with(sdo.read_request(0x2040))
                w.parameters.complete(sdo.read_request(0x2040), bytes.fromhex("4f 40 20 00 01 00 00 00"))
                w.bar.tabs.setCurrentIndex(2)
                self.assertIs(w.iap.get_link(), link)
                self.assertFalse(w.waves)
                self.assertIsNone(w.flash)
                for index in (3, 4, 0):
                    w.bar.tabs.setCurrentIndex(index)
                    self.assertIs(w.parameter_link(), link)
                for code in (ZERO, IDENTIFY, CALIBRATE, DISABLE):
                    w.request(code)
                    w.busy = False
                self.assertEqual(link.request.call_args_list,
                                 [call(code) for code in (ZERO, IDENTIFY, CALIBRATE, DISABLE)])
                link.closing.set.assert_not_called()
            finally:
                w.worker = None
                w.close()

    def test_flash_driver_dependency_is_local(self):
        from app import gd_flash
        with patch.dict(sys.modules, {"pylink":None}):
            with self.assertRaisesRegex(RuntimeError, "requirements-jlink"):
                gd_flash.driver()
