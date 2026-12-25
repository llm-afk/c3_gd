"""C3 parameter codec and the Qt panel. No USB detection or CAN I/O."""
import unittest
from unittest.mock import Mock

from PySide6.QtCore import Qt
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication, QComboBox, QLineEdit, QPushButton

from app.communication import sdo
from app.communication.drive_status import DISABLE
from app.communication.protocol import command_bytes
from app.ui.parameters import format_value, parse_input
from app.ui.window import Window


class CodecTests(unittest.TestCase):
    def test_wire_types_and_boundaries(self):
        for index, value, raw in (
            (0x2040, 127, "2f 40 20 00 7f 00 00 00"),
            (0x2257, 65535, "2b 57 22 00 ff ff 00 00"),
            (0x2251, 24., "23 51 22 00 00 00 c0 41"),
        ):
            write = bytes.fromhex(raw)
            self.assertEqual(sdo.write_request(index, value), write)
            sdo.validate_request(write)
            read = sdo.read_request(index)
            self.assertEqual(read, b"\x40" + write[1:4] + bytes(4))
            ack = bytes([write[0] + 32]) + write[1:]
            self.assertEqual(sdo.decode_response(read, ack), value)
            with self.assertRaises(ValueError):
                sdo.decode_response(write, ack)
        self.assertEqual(parse_input(sdo.ENTRIES[0x2257], "0xff"), 255)
        self.assertEqual(parse_input(sdo.ENTRIES[0x2301], "2.45e-5"), 2.45e-5)

    def test_round_trip_through_value_field_text(self):
        for index, value in ((0x2210, 2000.0), (0x2252, 100.0), (0x2207, 200.0), (0x2208, 1), (0x2204, 2.45e-5), (0x2250, 12), (0x2040, 127), (0x2101, 3), (0x2105, 4)):
            entry = sdo.ENTRIES[index]
            write = sdo.write_request(index, value)
            raw = bytes([write[0] + 32]) + write[1:]
            actual = sdo.decode_response(sdo.read_request(index), raw)
            parsed = parse_input(entry, format_value(entry, actual))
            self.assertEqual(sdo.write_request(index, parsed), write)

    def test_drive_decides_parameter_limits_and_read_only_access(self):
        for index, value in ((0x2040, 0), (0x2040, 128), (0x2255, 2), (0x2256, 2),
                             (0x2226, 255), (0x2100, 42), (0x2508, 1.0)):
            sdo.validate_request(sdo.write_request(index, value))

    def test_unencodable_parameters_are_not_sent(self):
        for index, value in ((0x2040, 256), (0x2257, 65536), (0x2258, -1),
                             (0x2226, 256), (0x2250, 1.1), (0x2200, float("inf")),
                             (0x2200, float("nan")), (0x2200, 1e50), (0x2200, 1e-50),
                             (0x2002, 65536), (0x2104, 256), (0x2108, 1)):
            with self.subTest(index=index, value=value), self.assertRaises(ValueError):
                sdo.write_request(index, value)
        for raw in (bytes(7), bytes.fromhex("2b 40 20 00 01 00 00 00"),
                    bytes.fromhex("40 40 20 01 00 00 00 00"), bytes.fromhex("2b 04 21 00 01 00 00 00")):
            with self.assertRaises(ValueError):
                sdo.validate_request(raw)
        for text in ("1e-1000", "1e-9999999999999999999999999"):
            with self.assertRaises(ValueError):
                parse_input(sdo.ENTRIES[0x2200], text)


class ParameterUITests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        self.win = w = Window(auto=False)
        w.timer.stop()
        self.link = w.worker = Mock()
        self.link.closing.is_set.return_value = False
        self.link.process.is_alive.return_value = True
        self.link.supervise.return_value = None
        self.link.samples.read.return_value = None
        w.show()
        w.activateWindow()
        self.page = w.parameters
        w.bar.tabs.setCurrentIndex(1)
        self.app.processEvents()

    def tearDown(self):
        self.win.worker = None
        self.win.close()
        self.app.processEvents()

    def event(self, kind, data):
        self.link.drain_events.return_value = [(kind, data)]
        self.win.poll()
        self.win.refresh()
        self.app.processEvents()

    def connect(self, node=1):
        self.event("open", (node, (1000000, 4000000, .85, .8)))

    def reply(self, data):
        self.event("sdo", (self.page.pending, bytes.fromhex(data) if data else None))

    def action(self, index, name):
        p = self.page
        row = tuple(sdo.VISIBLE).index(index)
        widget = p.table.cellWidget(row, 5).findChild(QPushButton, name)
        QTest.mouseClick(widget, Qt.LeftButton)

    def test_renumber_handoff(self):
        self.connect()
        self.win.fields[2].setValue(4)
        self.event("restarting", 3)
        self.assertIsNone(self.win.parameter_link())
        self.event("address_ready", 3)
        self.link.resume_node.assert_called_once_with(3)
        self.event("renumbered", (3, 0))
        self.assertEqual(self.page.values[0x2040].text(), "3")
        self.assertEqual(self.win.values(), (0,)*5)
        self.assertEqual(self.page.node, 3)
        self.assertEqual(self.win.choice.currentData(), 3)
        self.assertIs(self.win.parameter_link(), self.link)

    def test_columns_permissions_and_row_style(self):
        p = self.page
        table = p.table
        self.assertEqual(len(p.values), len(sdo.VISIBLE))
        self.assertEqual(len(p.findChildren(QLineEdit)), len(sdo.VISIBLE))
        self.assertEqual(p.status.text(), "")
        self.win.resize(850, 560)
        self.app.processEvents()
        self.assertEqual(table.horizontalScrollBar().maximum(), 0)
        for row, (index, entry) in enumerate(sdo.VISIBLE.items()):
            field = p.values[index]
            self.assertEqual(table.item(row, 2).text(), "float" if entry.kind == "float32" else entry.kind)
            self.assertEqual(table.item(row, 3).text(), "RW" if entry.writable else "RO")
            self.assertEqual((field.text(), field.placeholderText()), ("", ""))
            self.assertFalse(field.isReadOnly())
            actions = table.cellWidget(row, 5)
            read, write = actions.findChildren(QPushButton)
            self.assertEqual((read.text(), write.text()), ("读取", "写入"))
            self.assertTrue(read.isEnabled())
            self.assertTrue(write.isEnabled())
            self.assertLessEqual(abs(read.width() - write.width()), 1)
            self.assertGreaterEqual(read.width(), 70)
        center = table.visualItemRect(table.item(1, 1)).center()
        QTest.mouseClick(table.viewport(), Qt.LeftButton, Qt.NoModifier, center)
        self.assertFalse(table.selectedItems())
        self.link.parameter.assert_not_called()

    def test_uniform_rows_and_actions_on_hover(self):
        table = self.page.table
        viewport = table.viewport()
        self.assertFalse(table.alternatingRowColors())
        QTest.mouseMove(self.page.batch)
        self.app.processEvents()
        baseline = viewport.grab().toImage()
        for row in (1, 2):
            for col in range(table.columnCount()):
                point = table.visualRect(table.model().index(row, col)).center()
                QTest.mouseMove(viewport, point)
                self.app.processEvents()
                self.assertEqual(viewport.grab().toImage(), baseline, (row, col))
        QTest.mouseMove(self.page.batch)
        self.app.processEvents()
        self.assertEqual(viewport.grab().toImage(), baseline)

        def write_image(row):
            return table.cellWidget(row, 5).findChild(QPushButton, "write").grab().toImage()

        self.assertEqual(write_image(1), write_image(2))
        self.link.parameter.assert_not_called()

    def test_configuration_only(self):
        self.action(0x2040, "read")
        self.assertIn("未连接", self.page.status.text())
        self.assertEqual(len(self.page.values), 30)
        for index in (0x2000,0x2002,0x2104,0x2100,0x2255,0x2272,0x2533):
            self.assertNotIn(index, self.page.values)
            self.assertIn(index, sdo.ENTRIES)
        self.assertEqual(sdo.write_request(0x2002, 1), command_bytes(1))
        self.connect()
        field = self.page.values[0x2206]
        field.setText("1")
        self.action(0x2206, "write")
        self.link.parameter.assert_called_once_with(bytes.fromhex("2f 06 22 00 01 00 00 00"))
        self.reply("80 06 22 00 00 00 00 00")
        self.assertIn("拒绝", self.page.status.text())
        self.assertEqual(field.text(), "1")

    def test_read_edit_write_same_field_and_cancel(self):
        self.connect()
        p = self.page
        field = p.values[0x2250]
        self.action(0x2250, "read")
        self.assertTrue(field.isReadOnly())
        self.reply("4b 50 22 00 0c 00 00 00")
        self.assertEqual(field.text(), "12")
        self.assertFalse(field.isReadOnly())
        self.page.batch.setFocus()
        QTest.mouseClick(field, Qt.LeftButton)
        QTest.keyClicks(field, "17")
        self.assertEqual(field.text(), "17")
        self.assertIn("#ffffff", field.styleSheet())
        QTest.keyClick(field, Qt.Key_Return)
        self.link.parameter.assert_called_once_with(sdo.read_request(0x2250))
        self.action(0x2250, "write")
        self.link.parameter.assert_called_with(sdo.write_request(0x2250, 17))
        self.assertTrue(field.isReadOnly())
        self.reply("60 50 22 00 00 00 00 00")
        self.assertEqual(self.link.parameter.call_count, 2)
        self.assertIsNone(p.pending)
        self.assertEqual(field.text(), "17")
        self.assertFalse(field.isReadOnly())
        self.action(0x2250, "read")
        p.interrupt()
        self.assertFalse(field.isReadOnly())
        self.assertEqual(field.text(), "17")
        self.assertIn("中断", p.status.text())
        self.link.request.assert_not_called()

    def test_write_keeps_input_until_manual_read(self):
        self.connect(9)
        p = self.page
        field = p.values[0x2251]
        QTest.keyClicks(field, "24")
        QTest.keyClick(field, Qt.Key_Return)
        self.link.parameter.assert_not_called()
        self.action(0x2251, "write")
        self.reply("60 51 22 00 00 00 00 00")
        self.assertEqual(field.text(), "24")
        self.assertIn("写入成功", p.status.text())
        self.assertIsNone(p.pending)
        self.link.parameter.assert_called_once_with(sdo.write_request(0x2251, 24))
        self.action(0x2251, "read")
        self.link.parameter.assert_called_with(sdo.read_request(0x2251))
        self.reply("43 51 22 00 00 00 c8 41")
        self.assertIn("已读取", p.status.text())
        self.assertEqual(float(p.values[0x2251].text()), 25)
        self.action(0x2251, "write")
        self.reply("80 51 22 00 00 00 00 00")
        self.assertIn("拒绝", p.status.text())
        self.action(0x2251, "write")
        self.reply(None)
        self.assertEqual(field.text(), "25.0")
        self.assertIn("未收到", p.status.text())
        self.assertFalse(field.isReadOnly())
        self.assertEqual(self.link.parameter.call_count, 4)
        self.link.request.assert_not_called()

    def test_one_click_uses_entire_index_order(self):
        p = self.page
        self.assertFalse(p.findChildren(QComboBox))
        self.assertEqual(p.batch.text(), "一键读取")
        self.assertEqual([p.table.horizontalHeaderItem(c).text() for c in range(p.table.columnCount())],
                         ["Index", "参数名称", "类型", "权限", "数值", "操作"])
        self.assertEqual([int(p.table.item(r, 0).text(), 16) for r in range(p.table.rowCount())],
                         sorted(sdo.VISIBLE))
        self.assertNotIn(0x2000, p.values)
        self.assertIn(0x2000, sdo.ENTRIES)
        self.assertFalse(any("Flash" in btn.text() for btn in p.findChildren(QPushButton)))
        p.batch.click()
        self.link.read_all.assert_not_called()
        self.connect()
        p.values[0x2251].setText("26")
        p.batch.click()
        self.link.read_all.assert_called_once_with()
        self.assertTrue(p.values[0x2251].isReadOnly())
        for i in sdo.VISIBLE:
            request = sdo.read_request(i)
            cs = 0x80 if i == 0x2205 else {1: 0x4f, 2: 0x4b, 4: 0x43}[sdo.ENTRIES[i].size]
            self.event("scan", (request, bytes([cs]) + request[1:]))
        self.event("scan_done", "complete")
        self.assertIn("1 项读取失败", p.status.text())
        self.assertEqual(p.values[0x2205].placeholderText(), "读取失败")
        self.assertEqual(p.values[0x2303].text(), "0.0")
        self.assertEqual(p.values[0x2251].text(), "0.0")
        self.assertFalse(p.values[0x2251].isReadOnly())
        self.assertFalse(p.values[0x2205].isReadOnly())
        self.assertEqual(p.batch.text(), "一键读取")
        self.link.parameter.assert_not_called()
        self.link.request.assert_not_called()

    def test_scan_interruption_and_reconnect(self):
        self.connect()
        p = self.page
        p.batch.click()
        p.values[0x2251].setFocus()
        QTest.keyClick(p.values[0x2251], Qt.Key_Escape)
        self.link.request.assert_called_once_with(DISABLE)
        self.event("scan", (sdo.read_request(0x2250), bytes.fromhex("4b 50 22 00 0c 00 00 00")))
        self.assertEqual(p.values[0x2250].text(), "")
        self.assertFalse(p.pending or p.scanning)
        p.values[0x2251].setText("25")
        self.event("usb", "lost")
        self.assertEqual(p.values[0x2251].text(), "")
        self.connect(2)
        self.link.read_all.assert_called_once_with()
        self.link.parameter.assert_not_called()

    def test_scan_stop_timeout_and_tab_switch(self):
        self.connect()
        p = self.page
        p.batch.click()
        p.batch.click()
        self.link.cancel_read_all.assert_called_once_with()
        self.event("scan_done", "cancelled")
        p.batch.click()
        self.event("scan", (sdo.read_request(0x2040), None))
        self.event("scan_done", "timeout")
        self.assertEqual(p.values[0x2040].placeholderText(), "超时")
        self.assertIn("0x2040", p.status.text())
        self.assertFalse(p.scanning)
        p.batch.click()
        self.win.bar.tabs.setCurrentIndex(0)
        self.assertEqual(self.link.cancel_read_all.call_count, 2)
        self.event("scan_done", "cancelled")
        self.assertFalse(p.scanning)
        self.link.parameter.assert_not_called()
