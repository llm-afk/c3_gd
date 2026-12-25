"""Offline panel navigation. No worker process, adapter discovery or motor."""
import unittest
from time import perf_counter
from unittest.mock import Mock, call, patch

import numpy as np
from PySide6.QtCore import Qt
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication, QPushButton

from app.communication.drive_status import DISABLE
from app.ui.window import Window


class PanelTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        self.win = win = Window(auto=False)
        win.timer.stop()
        win.show()
        win.activateWindow()
        self.app.processEvents()
        self.link = win.worker = Mock()
        self.link.closing.is_set.return_value = False
        self.link.process.is_alive.return_value = True
        self.link.supervise.return_value = None
        self.link.samples.read.return_value = None

    def tearDown(self):
        self.win.worker = None
        self.win.close()
        self.app.processEvents()

    def event(self, kind, data):
        self.link.drain_events.return_value = [(kind, data)]
        self.win.poll()
        self.win.refresh()
        self.app.processEvents()

    def switch(self, index):
        tabs = self.win.bar.tabs
        QTest.mouseClick(tabs, Qt.LeftButton, Qt.NoModifier, tabs.tabRect(index).center())
        self.app.processEvents()
        self.assertEqual(tabs.currentIndex(), index)

    def test_blank_target_releases_discovery(self):
        self.win.retry_usb = True
        self.switch(3)
        self.link.closing.set.assert_called_once()
        self.assertFalse(self.win.retry_usb)
        # Offline CAN discovery (including a blank target with no CANable)
        # must not disable J-Link first-time programming.
        self.assertTrue(self.win.flash.available())
        self.link.process.is_alive.return_value = False
        self.link.drain_events.return_value = []
        self.win.poll()
        self.assertTrue(self.win.flash.available())
        self.assertIsNone(self.win.flash.job)

    def test_flash_confirmation_auto_disconnects_can_then_resumes(self):
        self.event("open", (1, (1000000,4000000,.75,.65)))
        self.switch(3)
        self.link.closing.set.assert_not_called()
        # Opening the tab does not disturb live CAN; confirming the flash start
        # is handled by flash_running(True) from FlashPanel.
        self.assertTrue(self.win.flash.available())
        self.win.auto_connect = True
        self.win.flash_running(True)
        self.link.closing.set.assert_called_once()
        self.assertFalse(self.win.online)
        self.assertTrue(self.win.resume_can_after_jlink)
        self.win.flash_running(False)
        self.assertFalse(self.win.manual_stop)
        self.assertTrue(self.win.retry_usb)

    def test_small_windows(self):
        w=self.win
        for width,height in ((500,340),(850,430),(1090,690)):
            w.resize(width,height)
            self.app.processEvents()
            self.assertEqual((w.width(),w.height()),(width,height))
            self.assertTrue(all(p.plot_rect().height()>25 for p in w.plots))
            self.assertGreater(w.sliders[0].width(),30)
            self.assertLessEqual(w.plots[-1].geometry().bottom(),w.control.height())
        self.switch(5)
        self.assertTrue(w.motor_test.isVisible())
        self.link.request.assert_not_called()

    def test_waiting_is_not_a_fault(self):
        win = self.win
        self.link.process.is_alive.return_value = False
        self.event("usb", "adapter missing")
        self.assertTrue(win.retry_usb)
        for index in (1, 2, 0):
            self.switch(index)
            win.refresh()
            self.assertEqual(win.drive_text.text(), "等待 CANable")
            self.assertTrue(win.drive_text.isVisible())
            self.assertTrue(win.faults.isHidden())
            self.assertFalse(win.faults.items)
            self.assertIsNone(win.worker)

    def test_switch_keeps_snapshot_and_does_not_submit_pending_edit(self):
        win = self.win
        win.online = True
        win.fields[1].setValue(1.25)
        win.push(np.zeros((10001, 10)))
        win.timeline.toggle_pause()
        win.timeline.set_range(4, 7)
        win.timeline.manual_y[1] = (-3, 4)
        frozen = win.timeline.frozen
        width = win.plots[0].width()
        self.link.reset_mock()
        field = win.fields[1]
        field.setFocus()
        field.selectAll()
        QTest.keyClicks(field, "19.2")
        self.switch(1)
        self.assertEqual(win.bar.tabs.tabText(1), "参数读写")
        self.assertTrue(win.parameters.isVisible())
        self.assertFalse(any(btn.isVisible() and btn.text() == "失能"
                             for btn in win.findChildren(QPushButton)))
        self.assertFalse(win.sidebar.isVisible() or any(p.isVisible() for p in win.plots))
        self.switch(0)
        self.assertTrue(win.sidebar.isVisible() and win.disable.isVisible())
        self.assertEqual(win.plots[0].width(), width)
        self.assertIs(win.timeline.frozen, frozen)
        self.assertEqual((win.timeline.span, win.timeline.end), (4, 7))
        self.assertEqual(win.timeline.manual_y, {1: (-3, 4)})
        self.assertEqual(field.value(), 1.25)
        self.assertIs(win.worker, self.link)
        self.link.request.assert_not_called()
        self.link.publish.assert_not_called()

    def test_parameters_retain_node_selection_faults_and_disable(self):
        win = self.win
        self.switch(1)
        self.event("nodes", [1, 42])
        self.assertTrue(win.choice.isVisible())
        win.choice.activated.emit(2)
        self.link.select_node.assert_called_once_with(42)
        win.online = True
        for mask in (1 << 12, 0):
            win.push(np.array([[perf_counter(), 0, 0, 0, 0, 0, 0, 25, 27, mask]]))
            win.refresh()
            self.assertEqual(win.faults.items, ("12   编码器未校准",) if mask else ())
        QTest.keyClick(win.bar.tabs, Qt.Key_Escape)
        self.link.request.assert_called_once_with(DISABLE)
        self.switch(0)
        win.disable.click()
        self.assertEqual(self.link.request.call_args_list, [call(DISABLE), call(DISABLE)])
        self.event("usb", "lost")
        self.assertIn("确认失能", win.notice.text())
        self.assertTrue(win.notice.isVisible())
        self.assertEqual(win.fault_code.text(), "—")

    def test_unchanged_feedback_expires_without_new_samples(self):
        w = self.win
        w.online = True
        w.push(np.array([[20., 0, 0, 0, 0, 0, 0, 23.7, -3276.8, 0x1000]]))
        with patch("app.ui.window.perf_counter", return_value=20.05) as now:
            w.refresh()
            self.assertEqual([t.text() for t in w.temps], ["23.7 °C", "—"])
            self.assertEqual(w.fault_code.text(), "0x00001000")
            with patch.object(w.temps[0], "setText", wraps=w.temps[0].setText) as set_text:
                w.refresh()
                now.return_value = 20.21
                w.refresh()
                self.assertEqual(w.drive_text.text(), "反馈中断")
                self.assertEqual(w.fault_code.text(), "—")
                set_text.assert_not_called()
                now.return_value = 20.26
                w.refresh()
                set_text.assert_called_once_with("—")
            w.push(np.array([[20.26, 0, 0, 0, 0, 0, 0, 23.7, 0, 0]]))
            w.refresh()
            self.assertEqual(w.drive_text.text(), "已连接")
            self.assertEqual([t.text() for t in w.temps], ["23.7 °C", "0.0 °C"])
            self.assertEqual(w.fault_code.text(), "0x00000000")

    def test_fault_code_and_live_bit_list_below_temperatures(self):
        w = self.win
        w.online = True
        self.assertIs(w.fault_code.parentWidget(), w.temps[1].parentWidget())
        self.assertGreater(w.fault_code.y(), w.temps[1].y())
        w.initial_fault = 12

        def push(mask, age=0):
            w.push(np.array([[perf_counter()-age, 0, 0, 0, 0, 0, 0, 28, 32, mask]]))
            w.refresh()
            self.app.processEvents()

        push(-1)
        self.assertEqual(w.fault_title.text(), "主错误码")
        self.assertEqual(w.fault_code.text(), "12")
        push(0x41000)
        self.assertEqual(w.fault_title.text(), "错误码")
        self.assertEqual(w.fault_code.text(), "0x00041000")
        self.assertIn("#ffffff", w.fault_code.styleSheet())
        self.assertTrue(w.faults.item(0).textAlignment() & Qt.AlignRight)
        self.assertEqual(w.faults.items, ("12   编码器未校准", "18   驱动器过温"))
        self.assertGreater(w.faults.y(), w.fault_code.y())
        self.assertTrue(w.faults.isVisible())
        push(0x40000)
        self.assertEqual(w.faults.items, ("18   驱动器过温",))
        push(0)
        self.assertEqual(w.fault_code.text(), "0x00000000")
        self.assertTrue(w.faults.isHidden())
        w.resize(850, 560)
        push(0xffffffff)
        self.assertEqual(w.faults.count(), 29)
        self.assertGreater(w.faults.verticalScrollBar().maximum(), 0)
        self.assertEqual(w.faults.items[-1], "31   未知故障")
        push(0x1000, age=1)
        self.assertEqual(w.fault_code.text(), "—")
        self.assertTrue(w.faults.isHidden())
        self.assertEqual(w.notice.text(), "PDO 反馈中断")
