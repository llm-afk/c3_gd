"""Offline Qt drag/drop through the same MIME payloads as the legend rows."""
import unittest

from PySide6.QtCore import QMimeData, QPoint, Qt, QTimer
from PySide6.QtGui import QContextMenuEvent, QDragEnterEvent, QDragMoveEvent, QDropEvent
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication, QMenu

from app.ui.window import Window


class WaveDropTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        self.window = Window(auto=False)
        self.addCleanup(self.window.close)
        self.window.timer.stop()
        self.window.bar.tabs.setCurrentIndex(4)
        self.window.show()
        self.app.processEvents()
        self.rtt, self.hss = self.window.waves
        self.window.probe_pages.setCurrentWidget(self.hss)
        self.app.processEvents()

    def drop(self, chart, mime, y=None):
        pos = QPoint(chart.width() // 2, chart.height() // 2 if y is None else y)
        before = [list(group) for group in chart.groups]
        for kind in (QDragEnterEvent, QDragMoveEvent, QDropEvent):
            event = kind(pos, Qt.MoveAction, mime, Qt.LeftButton, Qt.NoModifier)
            self.app.sendEvent(chart, event)
            if not event.isAccepted():
                self.assertEqual(chart.groups, before)
                return False
            if kind is not QDropEvent:
                self.assertEqual(chart.groups, before)
        self.app.processEvents()
        return True

    def test_first_drop_overlay_split_move_and_deduplicate(self):
        for page in (self.hss, self.rtt):
            self.window.probe_pages.setCurrentWidget(page)
            self.app.processEvents()
            chart = page.chart
            a, b, c = chart.names[:3]
            self.assertEqual(chart.groups, [[]])
            chart.grab()
            self.assertEqual(len(chart.lanes), 1)
            self.assertTrue(self.drop(chart, page.legend[0].mime_data()))
            self.assertEqual(chart.groups, [[a]])
            self.assertTrue(self.drop(chart, page.legend[1].mime_data()))
            self.assertEqual(chart.groups, [[a, b]])
            self.drop(chart, page.legend[1].mime_data())
            self.assertEqual(chart.groups, [[a, b]])
            self.assertTrue(self.drop(chart, page.legend[2].mime_data(), chart.height() - 3))
            self.assertEqual(chart.groups, [[a, b], [c]])
            self.assertTrue(self.drop(chart, page.legend[1].mime_data(), 3 * chart.height() // 4))
            self.assertEqual(chart.groups, [[a], [c, b]])
            self.assertTrue(self.drop(chart, page.legend[0].mime_data(), 3 * chart.height() // 4))
            self.assertEqual(chart.groups, [[], [c, b, a]])
        self.assertIsNone(self.window.worker)

    def test_foreign_mode_and_plain_text_rejected(self):
        for page, other in ((self.hss, self.rtt), (self.rtt, self.hss)):
            self.window.probe_pages.setCurrentWidget(page)
            self.app.processEvents()
            plain = QMimeData()
            plain.setText(page.chart.names[0])
            self.assertFalse(self.drop(page.chart, plain))
            self.assertFalse(self.drop(page.chart, other.legend[0].mime_data()))
            self.assertEqual(page.chart.groups, [[]])
        self.assertIsNone(self.window.worker)

    def delete_at(self, chart, index):
        pos = QPoint(chart.width() // 2, round((index + .5) * chart._lane_height()))
        event = QContextMenuEvent(QContextMenuEvent.Mouse, pos, chart.mapToGlobal(pos))
        actions = []

        def choose_delete():
            menu = self.app.activePopupWidget()
            if isinstance(menu, QMenu):
                actions.extend(action.text() for action in menu.actions())
                if actions == ["删除此分图"]:
                    point = menu.actionGeometry(menu.actions()[0]).center()
                    QTest.mouseClick(menu, Qt.LeftButton, Qt.NoModifier, point)
                else:
                    menu.close()

        # Works with either asynchronous popup() or a nested exec() event loop.
        QTimer.singleShot(0, choose_delete)
        self.app.sendEvent(chart, event)
        self.app.processEvents()
        self.assertEqual(actions, ["删除此分图"])

    def test_drag_edges_then_delete_right_clicked_plot(self):
        for page in (self.hss, self.rtt):
            self.window.probe_pages.setCurrentWidget(page)
            self.app.processEvents()
            chart = page.chart
            names = list(chart.names)
            a, b, c = names[:3]
            self.assertEqual(chart.active, 0)
            self.assertTrue(self.drop(chart, page.legend[0].mime_data()))
            self.assertTrue(self.drop(chart, page.legend[1].mime_data(), 3))
            self.assertTrue(self.drop(chart, page.legend[2].mime_data(), chart.height() - 3))
            self.assertEqual(chart.groups, [[b], [a], [c]])
            self.assertEqual(chart.active, 2)
            self.delete_at(chart, 1)
            self.assertEqual(chart.groups, [[b], [c]])
            self.delete_at(chart, 0)
            self.assertEqual(chart.groups, [[c]])
            self.delete_at(chart, 0)
            self.assertEqual(chart.groups, [[]])
            self.assertEqual(chart.active, 0)
            self.assertEqual(chart.names, names)
            self.assertEqual(len(page.legend), len(names))
            self.assertTrue(self.drop(chart, page.legend[0].mime_data()))
            self.assertEqual(chart.groups, [[a]])
        self.assertIsNone(self.window.worker)

    def test_insert_near_either_side_of_gap_with_empty_plot(self):
        for page in (self.hss, self.rtt):
            self.window.probe_pages.setCurrentWidget(page)
            self.app.processEvents()
            chart = page.chart
            a, b, c = chart.names[:3]
            chart.place(b, 0, False)
            chart.place(b, 1, True)
            self.app.processEvents()
            gap = round(chart._lane_height())
            self.assertTrue(self.drop(chart, page.legend[2].mime_data(), gap - 2))
            self.assertEqual(chart.groups, [[], [c], [b]])
            chart.place(b, 1, False)
            gap = round(2 * chart._lane_height())
            self.assertTrue(self.drop(chart, page.legend[0].mime_data(), gap + 2))
            self.assertEqual(chart.groups, [[], [c, b], [a], []])

    def test_empty_plot_keeps_grid_until_explicit_removal(self):
        for page in (self.hss, self.rtt):
            self.window.probe_pages.setCurrentWidget(page)
            chart = page.chart
            chart.place(chart.names[1], 0, False)
            for index in (1, 1):
                chart.place(chart.names[1], index, True)
            self.app.processEvents()
            row = page.legend[1]
            self.assertEqual(chart.groups, [[], [chart.names[1]], []])
            chart.grab()
            rects = [lane[0] for lane in chart.lanes]
            self.assertEqual(len(rects), 3)

            def check_empty_grid(index):
                image = chart.grab().toImage()
                self.assertEqual([lane[0] for lane in chart.lanes], rects)
                r, ratio = rects[index], image.devicePixelRatio()
                # Check that the empty plot still renders vertical grid lines.
                y = round((r.top() + r.height() / 3) * ratio)
                xs = range(round((r.left() + 3) * ratio), round((r.right() - 3) * ratio))
                hits = sum(image.pixelColor(x, y).name() == "#202c38" for x in xs)
                self.assertGreaterEqual(hits, 2)
                self.assertLess(hits, len(xs) // 2)

            self.assertTrue(self.drop(chart, row.mime_data(), chart.height() // 6))
            self.assertEqual(chart.groups, [[chart.names[1]], [], []])
            check_empty_grid(1)
            removed = chart.names[1]
            row.remove.click()
            self.assertNotIn(removed, chart.names)
            self.assertNotIn(removed, [item.name for item in page.legend])
            if page is self.hss:
                self.assertNotIn(removed, page.selected)
            self.assertEqual(chart.groups, [[], [], []])
            check_empty_grid(0)
            self.delete_at(chart, 0)
            self.assertEqual(chart.groups, [[], []])

    def test_diagonal_pan_stays_with_pressed_plot(self):
        for page in (self.hss, self.rtt):
            self.window.probe_pages.setCurrentWidget(page)
            page.run.click()
            page.timer.stop()
            chart = page.chart
            a, b, c = chart.names[:3]
            chart.place(a, 0, False)
            chart.place(b, 0, False)
            chart.place(c, 1, True)
            self.app.processEvents()
            chart.grab()
            (rect, plot, lo, hi), (other_rect, other, _, _) = chart.lanes
            end, span = chart.end, chart.span
            start = rect.center().toPoint()
            cross = other_rect.center().toPoint() + QPoint(34, 0)
            self.assertIsNone(chart.snapshot)
            QTest.mousePress(chart, Qt.LeftButton, Qt.NoModifier, start)
            QTest.mouseMove(chart, cross)
            QTest.mouseRelease(chart, Qt.LeftButton, Qt.NoModifier, cross)
            self.assertIsNotNone(chart.snapshot)
            self.assertLess(chart.end, end)
            self.assertEqual(chart.span, span)
            self.assertGreater(plot.manual[0], lo)
            self.assertGreater(plot.manual[1], hi)
            self.assertAlmostEqual(plot.manual[1] - plot.manual[0], hi - lo)
            self.assertIsNone(other.manual)
            self.assertEqual(chart.groups, [[a, b], [c]])

            chart.grab()
            end, first_range = chart.end, plot.manual
            up = cross - QPoint(20, 18)
            QTest.mousePress(chart, Qt.LeftButton, Qt.ControlModifier, cross)
            QTest.mouseMove(chart, up)
            QTest.mouseRelease(chart, Qt.LeftButton, Qt.ControlModifier, up)
            self.assertEqual(chart.end, end)
            self.assertEqual(plot.manual, first_range)
            self.assertIsNotNone(other.manual)
