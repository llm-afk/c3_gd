import queue
import tempfile
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace

from PySide6.QtWidgets import QApplication

from app.encoder_calibration import station
from app.ui.encoder_calibration import EncoderCalibrationPage
from app.ui.window import Window


class EncoderCalibrationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def test_worker_cycle_rejects_single_lane_before_touching_probe(self):
        probe = SimpleNamespace(lane=1, params=((2, 0x0C), (2, 0x14)))
        with self.assertRaisesRegex(RuntimeError, "只支持 A/B 同时校准"):
            station.cycle(None, None, None, lambda *_: None,
                          threading.Event(), probe, lambda *_: None)

    def test_page_exposes_only_ab_joint_mode_and_starts_idle(self):
        page = EncoderCalibrationPage()
        try:
            self.assertEqual(len(page.profile_fields), 2)
            self.assertEqual(page.go.text(), "连接检测")
            self.assertTrue(page.go.isEnabled())
            self.assertFalse(page.stop_btn.isEnabled())
            self.assertEqual([p[0] for p in page.profile()], [2, 2])
            self.assertIsNotNone(page.live_wave)
            self.assertGreaterEqual(page.live_wave.minimumHeight(), 108)
            self.assertLessEqual(page.live_wave.maximumHeight(), 124)
        finally:
            page.timer.stop()
            page.deleteLater()

    def test_page_event_state_and_finish(self):
        page = EncoderCalibrationPage()
        try:
            page.timer.stop()
            page.events = queue.Queue()
            page.stop = threading.Event()
            page.gate = SimpleNamespace(valid=3, request=0, decision=0)
            with tempfile.TemporaryDirectory() as tmp:
                page.path = Path(tmp)
                page.events.put(("phase", "测试阶段"))
                page.events.put(("channels", ["正常", "正常", "正常"]))
                page.events.put(("ready", 3))
                page.poll()
                self.assertEqual(page.banner.text(), "测试阶段")
                self.assertIn("正常", page.cards[0].text())
                self.assertEqual(page.go.text(), "开始校准 A/B")
                self.assertTrue(page.go.isEnabled())
                page.events.put(("end", None))
                page.poll()
                self.assertEqual(page.go.text(), "重新检测")
                self.assertIn("未确认恢复", page.banner.text())
        finally:
            page.deleteLater()

    def test_window_loads_page_lazily_and_mutually_excludes_flash(self):
        w = Window(auto=False)
        try:
            w.timer.stop()
            self.assertIsNone(w.encoder_calib)
            w.bar.tabs.setCurrentIndex(w.panels.index(w.motor_test))
            self.app.processEvents()
            self.assertIsInstance(w.encoder_calib, EncoderCalibrationPage)
            self.assertIs(w.motor_test.currentWidget(), w.encoder_calib)
            self.assertTrue(w.flash_available())
            w.encoder_calib.busy = True
            self.assertFalse(w.flash_available())
            w.encoder_calib.busy = False
        finally:
            w.worker = None
            w.close()

    def test_no_jlink_modules_imported_by_can_startup(self):
        import sys
        # CAN-only usage must not import pylink merely because the calibration
        # page exists in the same executable.
        self.assertNotIn("app.encoder_calibration.probe", sys.modules)

    def test_jlink_end_resumes_can_in_auto_mode_only(self):
        w = Window(auto=False)
        try:
            w.timer.stop()
            w.bar.tabs.setCurrentIndex(w.panels.index(w.motor_test))
            w.auto_connect = True
            w.manual_stop = True
            w.suspend_can_for_jlink()
            self.assertTrue(w.resume_can_after_jlink)
            w.encoder_calib.finished.emit()
            self.assertFalse(w.manual_stop)
            self.assertTrue(w.retry_usb)
            self.assertFalse(w.resume_can_after_jlink)
            # manual disconnect after J-Link must win again
            w.disconnect_can()
            self.assertTrue(w.manual_stop)
            self.assertFalse(w.retry_usb)
        finally:
            w.worker = None
            w.retry_usb = False
            w.close()

    def test_offline_or_flash_entry_does_not_auto_resume_can(self):
        w = Window(auto=False)
        try:
            w.timer.stop()
            w.bar.tabs.setCurrentIndex(w.panels.index(w.motor_test))
            w.suspend_can_for_jlink()
            self.assertFalse(w.resume_can_after_jlink)
            w.encoder_calib.finished.emit()
            self.assertFalse(w.retry_usb)
        finally:
            w.worker = None
            w.retry_usb = False
            w.close()

    def test_manual_can_connect_refused_while_calibration_busy(self):
        w = Window(auto=False)
        try:
            w.timer.stop()
            w.bar.tabs.setCurrentIndex(w.panels.index(w.motor_test))
            w.encoder_calib.busy = True
            w.toggle()
            self.assertIsNone(w.worker)
            self.assertIn("校准中", w.link_error)
            w.encoder_calib.busy = False
        finally:
            w.close()


if __name__ == "__main__":
    unittest.main()
