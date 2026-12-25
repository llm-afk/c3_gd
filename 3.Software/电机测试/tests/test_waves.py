"""Offline J-Link preview. Never open an adapter."""
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np
from PySide6.QtCore import Qt, QTimer, QPoint, QPointF
from PySide6.QtGui import QImage, QPainter, QWheelEvent
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication

from app.ui.symbol_picker import SymbolPicker
from app.ui.wave_data import Samples, PeakCache
from app.ui.wave_render import ACTUAL, TARGET, grid_pen, stroke, time_x
from app.ui.wave_page import EXAMPLES
from app.ui.window import Window


class TraceDataTests(unittest.TestCase):
    def test_time_scroll_preserves_spacing_and_pixel_phase(self):
        samples = 19 + np.arange(2000) / 20000.
        for dpr in (1., 1.25, 1.5, 1.75, 2.):
            start, width = 17.023, 1353
            x = time_x(samples, start, 10, 45, width, dpr)
            np.testing.assert_allclose(np.diff(x), width / 200000., atol=1e-10)
            for delta in (-.027, .025, .027):
                moved = time_x(samples, start+delta, 10, 45, width, dpr)
                shift = (x-moved)*dpr
                np.testing.assert_allclose(shift, round(shift[0]), atol=1e-9)
                exact = (samples-(start+delta))*width/10 + 45
                self.assertLessEqual(np.max(np.abs(exact-moved))*dpr, .500001)

    def test_grid_is_one_device_pixel_at_fractional_scales(self):
        image = QImage(100, 100, QImage.Format_RGB32)
        for dpr in (1., 1.25, 1.5, 1.75, 2.):
            image.setDevicePixelRatio(dpr)
            image.fill(Qt.black)
            with QPainter(image) as painter:
                painter.setPen(grid_pen("#202c38"))
                for n in range(8):
                    pos = 5 + n * 5.25
                    painter.drawLine(QPointF(pos, 1), QPointF(pos, 47))
                    painter.drawLine(QPointF(1, pos), QPointF(47, pos))
            self.assertEqual(sum(image.pixelColor(i, 3).blue() != 0 for i in range(100)), 8)
            self.assertEqual(sum(image.pixelColor(3, i).blue() != 0 for i in range(100)), 8)

    def test_spikes_and_tail_survive(self):
        x = np.arange(200003)
        y = np.zeros(len(x))
        y[20:22], y[-1] = [10, -15], 1
        xx, yy = PeakCache().select(x, y, 950)
        self.assertTrue(np.all(np.diff(xx) >= 0))
        self.assertLess(len(yy), 3000)
        np.testing.assert_array_equal(yy[yy != 0], [10, -15, 1])

    def test_peak_buckets_stay_aligned_while_scrolling(self):
        x = np.arange(1003)
        y = np.random.default_rng(5).normal(size=len(x))
        before, _ = PeakCache().select(x[:1000], y[:1000], 100)
        after, _ = PeakCache().select(x[3:], y[3:], 100, first_sample=3)
        np.testing.assert_array_equal(before[(before >= 10) & (before < 990)],
                                      after[(after >= 10) & (after < 990)])

    def test_peak_cache_reuses_only_the_same_absolute_blocks(self):
        x = np.arange(50000)
        y = np.random.default_rng(7).normal(size=len(x))
        y[14008:14010] = [910., -715.]
        y[6100:6500] = 0.
        y[48800] = np.nan
        cache = PeakCache()
        for first, length, width in [(0, 20000, 320), (1, 20000, 320), (501, 20000, 320),
                                     (502, 20000, 320), (19451, 20000, 320), (3, 20000, 320),
                                     (13000, 5000, 650), (14002, 15, 300), (5, 19000, 1),
                                     (30000, 20000, 320), (33000, 3000, 160), (0, 0, 300)]:
            stop = first + length
            args = x[first:stop], y[first:stop], width, first
            xx, yy = cache.select(*args)
            fresh_x, fresh_y = PeakCache().select(*args)
            np.testing.assert_array_equal(xx, fresh_x)
            np.testing.assert_array_equal(yy, fresh_y)
            np.testing.assert_array_equal(yy, y[xx])
            if length:
                self.assertEqual((xx[0], xx[-1]), (first, stop-1))
                self.assertEqual(np.nanmin(yy), np.nanmin(y[first:stop]))
                self.assertEqual(np.nanmax(yy), np.nanmax(y[first:stop]))
                self.assertTrue(np.all(np.diff(xx) > 0))
        self.assertIn(14008, PeakCache().select(x[:20000], y[:20000], 320)[0])

    def test_cached_peaks_follow_a_wrapping_ring(self):
        ring = Samples(3)
        ring.limit = 1200
        x = np.arange(6400)
        y = np.random.default_rng(1).normal(size=(len(x), 2))
        rows = np.column_stack([x, y])
        for i in range(0, 6100, 81):
            ring.append(rows[i:i+81])
            first = ring.written-ring.size
            for channel in range(2):
                xx, yy = ring.project(channel, ring.view(), 95, first)
                rx, ry = PeakCache().select(x[first:ring.written], y[first:ring.written, channel], 95, first)
                np.testing.assert_array_equal(xx, rx)
                np.testing.assert_array_equal(yy, ry)

    def test_reverse_pan_cached_extrema_and_retained_projection(self):
        x = np.arange(24000)
        y = np.random.default_rng(22).normal(size=len(x))
        y[7900:8200] = 0.
        y[2000] = np.nan
        cache = PeakCache()
        for start in (8000, 7868, 6420, 4200, 2763, 1930, 3281):
            args = x[start:start+8000], y[start:start+8000], 200, start
            result = cache.select(*args)
            ref = PeakCache().select(*args)
            np.testing.assert_array_equal(result, ref)
            if start > 2000:
                self.assertIs(result, cache.select(*args))
                self.assertFalse(result[0].flags.writeable or result[1].flags.writeable)

    def test_lazy_storage_and_column_removal_after_wrap(self):
        rows = np.arange(276).reshape(-1, 4)
        stream = Samples(4)
        self.assertEqual(stream.data.nbytes, 0)
        stream.limit = 16
        for start in range(0, len(rows), 7):
            stop = min(start+7, len(rows))
            stream.append(rows[start:stop])
            expected = rows[max(0, stop-16):stop]
            np.testing.assert_array_equal(stream.view(), expected)
            for channel in range(3):
                reduced = stream.without_channel(channel)
                self.assertEqual(reduced.written, stream.written)
                np.testing.assert_array_equal(reduced.view(), np.delete(expected, channel+1, axis=1))
                reduced.append(np.ones((2, 3)))
                np.testing.assert_array_equal(reduced.view()[-2:], np.ones((2, 3)))

    def test_no_line_across_non_finite_samples(self):
        from unittest.mock import Mock
        from app.ui.wave_render import draw_wave
        y = np.array([0., 4., np.nan, 11., np.inf, 5., 4., 8., -np.inf])
        painter = Mock()
        draw_wave(painter, np.arange(len(y)), y, ACTUAL, finite=False)
        parts = [call.args[0] for call in painter.drawPolyline.call_args_list]
        self.assertEqual([[p.x() for p in line] for line in parts], [[0., 1.], [5., 6., 7.]])
        self.assertEqual([[p.y() for p in line] for line in parts], [[0., 4.], [5., 4., 8.]])

    def test_overwrite_and_wrap(self):
        ring = Samples(2)
        ring.limit = 8
        rows = np.arange(52).reshape(-1, 2)
        for i in range(0, 12, 3):
            ring.append(rows[i:i+3])
            np.testing.assert_array_equal(ring.view(), rows[max(0, i-5):i+3])
        ring.append(rows[12:])
        np.testing.assert_array_equal(ring.view(), rows[-8:])


class WavePageTests(unittest.TestCase):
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

    def test_vertical_pan_only_repaints_affected_curves(self):
        for page in (self.hss, self.rtt):
            self.window.probe_pages.setCurrentWidget(page)
            page.run.click()
            page.timer.stop()
            chart = page.chart
            for i, name in enumerate(chart.names):
                chart.place(name, i, i > 0)
            self.app.processEvents()
            chart.pause()
            chart.grab()
            self.app.processEvents()
            rect, plot, low, high = chart.lanes[1]
            before = chart.grab().toImage()
            point = rect.center().toPoint()
            QTest.mousePress(chart, Qt.LeftButton, Qt.ControlModifier, point)
            QTest.mouseMove(chart, point + QPoint(0, 2))
            self.app.processEvents()  # initial hover/focus can invalidate the entire widget
            with patch.object(chart, "_draw_curves", wraps=chart._draw_curves) as paint:
                QTest.mouseMove(chart, point + QPoint(0, 6))
                self.app.processEvents()
                self.assertTrue(paint.called)
                self.assertTrue(all(c.args[1] is plot for c in paint.call_args_list))
            QTest.mouseRelease(chart, Qt.LeftButton, Qt.NoModifier, point + QPoint(0, 6))
            self.assertNotEqual(before, chart.grab().toImage())
            self.assertGreater(plot.manual[0], low)
            self.assertAlmostEqual(plot.manual[1]-plot.manual[0], high-low)

    def test_consistent_thin_strokes(self):
        for color in (ACTUAL, TARGET, *self.hss.chart.colors.values()):
            normal, focus = stroke(color), stroke(color, True)
            self.assertTrue(normal.isCosmetic() and focus.isCosmetic())
            self.assertEqual(normal.style(), Qt.SolidLine)
            self.assertLess(normal.widthF(), 1.)
            self.assertLess(normal.color().alpha(), focus.color().alpha())
            self.assertLess(focus.color().alpha(), 255)

    def test_one_tab_independent_views(self):
        tabs = self.window.bar.tabs
        self.assertEqual([tabs.tabText(i) for i in range(tabs.count())],
                         ["电机控制", "参数读写", "IAP 升级", "批量烧录", "J-Link", "电机测试"])
        self.hss.run.click()
        self.hss.chart.pause()
        snapshot = self.hss.chart.snapshot
        self.assertGreater(len(snapshot), 9000)
        self.hss.chart.append(np.array([[100., 1., 2., 3.]]))
        self.assertIs(self.hss.chart.rows(), snapshot)
        self.assertEqual(self.hss.chart.groups, [[]])
        for name in self.hss.chart.names:
            self.hss.chart.place(name, 0, False)
        self.hss.legend[0].eye.click()
        self.assertEqual(self.hss.chart.visible, [1, 2])
        self.assertEqual([b.text() for b in self.hss.mode_buttons], ["RTT","HSS"])
        for i in (0, 1, 1, 0, 1, 0, 1):
            stack = self.window.probe_pages
            stack.currentWidget().mode_buttons[i].click()
            self.assertEqual(stack.currentIndex(), i)
            self.assertEqual([b.isChecked() for b in stack.currentWidget().mode_buttons], [i == 0, i == 1])
        self.assertIs(self.hss.chart.rows(), snapshot)
        self.assertEqual(self.rtt.chart.groups, [[]])
        self.assertEqual(self.hss.chart.groups, [self.hss.chart.names])
        QTest.mouseDClick(self.hss.chart, Qt.LeftButton)
        self.assertEqual(self.hss.chart.rows()[-1, 0], 100.)
        self.hss.run.click()
        self.assertFalse(self.hss.timer.isActive())
        self.assertIsNone(self.window.worker)

    def test_file_then_picker(self):
        p = self.hss
        self.assertLess(p.source.y(), p.pick.y())
        with patch("app.ui.wave_page.W.QFileDialog.getOpenFileName",
                   return_value=("D:/example/test.elf","")), patch("app.ui.wave_page.SymbolPicker") as picker:
            picker.return_value.exec.return_value = True
            picker.return_value.chosen = [EXAMPLES[-1][0]]
            p.source.click()
            self.assertEqual(p.elf, Path("D:/example/test.elf"))
            self.assertIn("test.elf", p.source.text())
            self.assertEqual(p.chart.names, [EXAMPLES[-1][0]])
            picker.assert_called_once()
            p.pick.click()
            self.assertEqual(picker.call_count, 2)
            self.assertIsNone(self.window.worker)

    def picker(self, selected=()):
        dialog = SymbolPicker(self.hss, EXAMPLES, selected)
        self.addCleanup(dialog.close)
        dialog.show()
        self.app.processEvents()
        return dialog

    def test_tree_path_search_and_restore(self):
        d = self.picker(["axis_current_fb.current.ia"])
        self.assertTrue(d.groups["axis_current_fb.current"].isExpanded())
        self.assertFalse(d.groups["axis_fb"].isExpanded())
        d.query.setText("AXIS_FB .IA")
        self.assertTrue(d.groups["axis_current_fb"].isHidden())
        self.assertTrue(d.groups["axis_fb.current_offset"].isExpanded())
        d.fields["axis_fb.current_offset.ia"].setCheckState(0, Qt.Checked)
        d.query.clear()
        self.assertFalse(d.groups["axis_fb"].isExpanded())
        d.only.click()
        self.assertEqual(d.chosen, ["axis_current_fb.current.ia", "axis_fb.current_offset.ia"])
        self.assertTrue(d.groups["axis_fb.current_offset"].isExpanded())
        self.assertTrue(d.fields["axis_current_fb.current.ib"].isHidden())
        d.fields["axis_fb.current_offset.ia"].setCheckState(0, Qt.Unchecked)
        self.assertTrue(d.groups["axis_fb"].isHidden())
        d.clear()
        self.assertFalse(d.ok.isEnabled())

    def test_tree_clicks_toggle_once(self):
        d = self.picker()
        def click(item, offset=35):
            rect = d.tree.visualItemRect(item)
            pos = rect.center()
            pos.setX(rect.left()+offset)
            QTest.mouseClick(d.tree.viewport(), Qt.LeftButton, Qt.NoModifier, pos)
        click(d.groups["axis_current_fb"])
        click(d.groups["axis_current_fb.current"])
        self.assertFalse(d.chosen)
        click(d.fields["axis_current_fb.current.ib"], 8)
        click(d.fields["axis_current_fb.current.ia"])
        self.assertEqual(d.chosen, ["axis_current_fb.current.ib", "axis_current_fb.current.ia"])
        click(d.fields["axis_current_fb.current.ib"], 8)
        self.assertEqual(d.chosen, ["axis_current_fb.current.ia"])

    def test_picker_limit_and_cancel(self):
        selected = [name for name, _ in EXAMPLES[:12]]
        d = self.picker(selected)
        extra = d.fields[EXAMPLES[12][0]]
        extra.setCheckState(0, Qt.Checked)
        self.assertEqual(extra.checkState(0), Qt.Unchecked)
        d.clear()
        d.reject()
        self.assertEqual(len(selected), 12)

    def test_confirm_changes_visible_waves(self):
        p = self.hss
        p.run.click()
        names = ["axis_fb.current_offset.ia", "axis_current_fb.current.ia"]
        def confirm():
            dialog = QApplication.activeModalWidget()
            dialog.clear()
            for name in names:
                dialog.fields[name].setCheckState(0, Qt.Checked)
            dialog.ok.click()
        QTimer.singleShot(0, confirm)
        p.pick.click()
        self.assertEqual(p.chart.names, names)
        self.assertEqual(p.chart.rows().shape[1], 3)
        self.assertEqual([row.toolTip() for row in p.legend], names)
        self.assertIsNone(self.window.worker)

    def test_zoom_past_buffer_and_below_10us_without_hover_effect(self):
        page = self.hss
        page.run.click()
        chart = page.chart
        chart.place(chart.names[0], 0, False)
        pt = QPointF(chart.rect().center())
        def scroll(steps):
            event = QWheelEvent(pt, pt, QPoint(), QPoint(0, 120 * steps), Qt.NoButton,
                                Qt.NoModifier, Qt.ScrollUpdate, False)
            chart.wheelEvent(event)
        scroll(-8)
        self.assertGreater(chart.span, 30.)
        for _ in range(10):
            scroll(8)
        self.assertLess(chart.span, .00001)
        self.assertTrue(chart.span > 0)
        before = chart.grab().toImage()
        QTest.mouseMove(chart, pt.toPoint())
        self.assertEqual(before, chart.grab().toImage())
        QTest.mouseDClick(chart, Qt.LeftButton, Qt.NoModifier,
                           QPoint(chart.width()//2, chart.height()-5))
        self.assertEqual(chart.span, 10)
        self.assertIsNotNone(chart.snapshot)

    def test_compact_legends(self):
        for page in (self.hss, self.rtt):
            self.window.probe_pages.setCurrentWidget(page)
            self.app.processEvents()
            self.assertEqual([row.toolTip() for row in page.legend], page.chart.names)
            self.assertTrue(all(row.height() < 40 and not row.icon().isNull() for row in page.legend))
            for row in page.legend:
                row.click()
            self.assertEqual(page.chart.groups, [[]])
            self.assertTrue(all(row.eye.isVisible() for row in page.legend))
            for row in page.legend:
                page.chart.place(row.name, 0, False)
                self.assertTrue(row.eye.isVisible())
                self.assertFalse(row.eye.icon().isNull())
                QTest.mouseClick(row.eye, Qt.LeftButton)
                self.assertEqual(row.eye.toolTip(), "显示波形")
            self.assertEqual(page.chart.visible, [])
            self.assertEqual(page.chart.groups, [page.chart.names])
            for row in page.legend:
                QTest.mouseClick(row.eye, Qt.LeftButton)
                self.assertEqual(row.eye.toolTip(), "隐藏波形")
            self.assertEqual(page.chart.visible, [0, 1, 2])
            page.legend[1].eye.click()
            page.legend[1].remove.click()
            self.assertFalse(page.chart.hidden)
            self.assertTrue(page.legend[1].eye.isVisible())
            self.assertEqual(page.chart.visible, [0, 1])
            self.assertEqual(len(page.legend), 2)

    def test_eyes_default_open_and_independent_of_placement(self):
        for page in (self.hss, self.rtt):
            self.window.probe_pages.setCurrentWidget(page)
            self.app.processEvents()
            a, b, c = page.legend
            self.assertEqual(page.chart.groups, [[]])
            self.assertTrue(all(row.eye.isVisible() for row in page.legend))
            self.assertTrue(all(row.eye.toolTip() == "隐藏波形" for row in page.legend))
            opened = a.eye.icon().cacheKey()
            QTest.mouseClick(a.eye, Qt.LeftButton)
            self.assertNotEqual(a.eye.icon().cacheKey(), opened)
            self.assertEqual(page.chart.groups, [[]])
            self.assertEqual(page.chart.hidden, {a.name})
            page.chart.place(a.name, 0, False)
            self.assertFalse(page.chart.visible)
            QTest.mouseClick(a.eye, Qt.LeftButton)
            self.assertEqual(a.eye.icon().cacheKey(), opened)
            page.chart.place(b.name, 1, True)
            self.assertEqual(page.chart.groups, [[a.name], [b.name]])
            self.assertEqual(a.eye.x(), c.eye.x())
            self.assertLess(a.eye.geometry().right(), a.remove.x())
            QTest.mouseClick(a.eye, Qt.LeftButton)
            self.assertEqual(page.chart.visible, [1])
            QTest.mouseClick(a.eye, Qt.LeftButton)
            self.assertEqual(page.chart.groups, [[a.name], [b.name]])
            self.assertEqual(page.chart.visible, [0, 1])

    def test_highlight_is_independent_of_eye_and_placement(self):
        for page in (self.hss, self.rtt):
            self.window.probe_pages.setCurrentWidget(page)
            page.run.click()
            chart = page.chart
            a, b, _ = page.legend
            chart.place(a.name, 0, False)
            chart.place(b.name, 0, False)
            self.app.processEvents()
            chart.pause()
            before = chart.grab().toImage()
            QTest.mouseClick(a, Qt.LeftButton)
            self.assertEqual(chart.highlighted, a.name)
            self.assertTrue(a.isChecked())
            self.assertEqual(chart.visible, [0, 1])
            self.assertNotEqual(before, chart.grab().toImage())
            QTest.mouseClick(b, Qt.LeftButton)
            self.assertEqual(chart.highlighted, b.name)
            self.assertFalse(a.isChecked())
            self.assertEqual(chart.visible, [0, 1])
            b.eye.click()
            self.assertEqual(chart.visible, [0])
            self.assertEqual(chart.highlighted, b.name)
            b.eye.click()
            QTest.mouseClick(b, Qt.LeftButton)
            self.assertIsNone(chart.highlighted)
            self.assertEqual(chart.grab().toImage(), before)
            a.click()
            a.remove.click()
            self.assertIsNone(chart.highlighted)
            self.assertEqual(chart.groups, [[b.name]])

    def test_vertical_zoom_is_local_and_survives_hiding(self):
        page = self.hss
        page.run.click()
        chart = page.chart
        for i in range(2):
            chart.place(chart.names[i], i, i > 0)
        self.app.processEvents()
        chart.grab()
        rect, plot, lo, hi = chart.lanes[0]
        self.assertLessEqual(chart.left, 40)
        self.assertGreater(np.ptp(chart.rows()[:,1])/(hi-lo), .88)
        pt = QPointF(10, rect.center().y())
        chart.wheelEvent(QWheelEvent(pt, pt, QPoint(), QPoint(0, 120), Qt.NoButton,
                                     Qt.NoModifier, Qt.ScrollUpdate, False))
        self.assertEqual(chart.span, 10)
        self.assertIsNotNone(plot.manual)
        self.assertIsNone(chart.plots[1].manual)
        page.legend[0].eye.click()
        page.legend[0].eye.click()
        chart.grab()
        self.assertIsNotNone(plot.manual)
        self.assertIsNone(chart.plots[1].manual)
        QTest.mouseDClick(chart, Qt.LeftButton, Qt.NoModifier, pt.toPoint())
        self.assertIsNone(plot.manual)
        self.assertIsNotNone(chart.snapshot)

    def test_preview_metrics_ignore_prefill_and_hidden_curves(self):
        for page in (self.hss, self.rtt):
            with patch("app.ui.wave_page.perf_counter", return_value=20.) as clock:
                page.run.click()
                page.timer.stop()
                self.assertEqual(page.model.text(), "—")
                self.assertEqual(page.swd.text(), "—")
                self.assertEqual(page.sample_rate.text(), "—")
                page.chart.place(page.legend[0].name, 0, False)
                page.legend[0].eye.click()
                page.chart.pause()
                clock.return_value = 21.
                page.generate()
                self.assertEqual(page.sample_rate.text(), "1.00 kHz")
                self.assertEqual(page.data_rate.text(), "12.0 KB/s")
                page.run.click()
                self.assertEqual(page.sample_rate.text(), "—")
                self.assertEqual(page.data_rate.text(), "—")

    def test_hss_rate_change_and_field_widths(self):
        page = self.hss
        page.selected = ["axis_current_fb.current.ia", "axis_current_fb.theta_e"]
        page.populate(page.selected)
        with patch("app.ui.wave_page.perf_counter", return_value=10.) as clock:
            page.run.click()
            page.timer.stop()
            clock.return_value = 11.
            page.generate()
            self.assertEqual(page.data_rate.text(), "6.0 KB/s")
            page.rate.setCurrentIndex(page.rate.findData(50))
            self.assertEqual(page.sample_rate.text(), "—")
            clock.return_value = 12.
            page.generate()
            self.assertEqual(page.sample_rate.text(), "20.00 kHz")
            self.assertEqual(page.data_rate.text(), "120.0 KB/s")
            self.assertTrue(np.all(np.diff(page.chart.rows()[:,0]) > 0))

    def test_new_selection_does_not_plot_or_reassign_columns(self):
        page = self.hss
        a, b, c = page.chart.names
        page.chart.place(c, 0, False)
        page.chart.place(a, 0, False)
        page.chart.place(b, 1, True)
        page.populate([a, EXAMPLES[5][0], c])
        self.assertEqual(page.chart.groups, [[c, a], []])
        self.assertEqual(page.chart.visible, [2, 0])
        page.chart.place(a, 1, False)
        self.assertEqual(page.chart.groups, [[c], [a]])
        page.legend[0].remove.click()
        self.assertEqual(page.chart.groups, [[c], []])
        page.chart.remove_plot(page.chart.plots[page.chart.active])
        self.assertEqual(page.chart.groups, [[c]])
        page.chart.remove_plot(page.chart.plots[page.chart.active])
        self.assertEqual(page.chart.groups, [[]])
        self.assertEqual(len(page.legend), 2)

    def test_deselect_removes_channel_and_preserves_other_samples(self):
        for page in (self.hss, self.rtt):
            self.window.probe_pages.setCurrentWidget(page)
            page.run.click()
            page.timer.stop()
            chart = page.chart
            a, b, c = chart.names
            chart.place(a, 0, False)
            chart.place(b, 1, True)
            chart.place(c, 1, False)
            chart.pause()
            before = chart.rows().copy()
            color = chart.colors[c]
            page.legend[1].remove.click()
            self.assertEqual(page.selected, [a, c])
            self.assertEqual(chart.groups, [[a], [c]])
            self.assertEqual(chart.colors[c], color)
            self.assertEqual(page.preview_indices, [0, 2])
            self.assertEqual(page.sample_bytes, 8)
            np.testing.assert_array_equal(chart.rows(), before[:, [0, 1, 3]])
            page.append_preview(np.array([10.]))
            self.assertEqual(chart.samples.view().shape[1], 3)
            chart.resume()
            self.assertEqual(chart.rows()[-1,0], 10.)
            page.legend[0].remove.click()
            page.legend[0].remove.click()
            self.assertEqual(page.selected, [])
            self.assertEqual(page.legend, [])
            self.assertEqual(chart.groups, [[], []])
            chart.grab()
            self.assertEqual(len(chart.lanes), 2)

            def select_again():
                dialog = QApplication.activeModalWidget()
                self.assertEqual(dialog.chosen, [])
                self.assertEqual(dialog.fields[b].checkState(0), Qt.Unchecked)
                dialog.fields[b].setCheckState(0, Qt.Checked)
                dialog.ok.click()
            QTimer.singleShot(0, select_again)
            page.pick.click()
            self.assertEqual(page.selected, [b])
            self.assertEqual(chart.names, [b])
            self.assertEqual(chart.groups, [[], []])
            self.assertTrue(page.timer.isActive())
            page.run.click()

    def test_moving_last_trace_preserves_plot_and_scale(self):
        page = self.hss
        page.run.click()
        chart = page.chart
        a, b = chart.names[:2]
        chart.place(a, 0, False)
        chart.place(b, 1, True)
        self.app.processEvents()
        chart.pause()
        chart.grab()
        first, second = chart.lanes
        chart.place(a, 1, False)
        chart.grab()
        self.assertEqual(chart.lanes[0], first)
        self.assertIs(chart.lanes[1][1], second[1])
        self.assertEqual(chart.groups, [[], [b, a]])

    def tear_off(self, index):
        tabs = self.window.bar.tabs
        start = tabs.tabRect(index).center()
        end = start + QPoint(45, 95)
        QTest.mousePress(tabs, Qt.LeftButton, Qt.NoModifier, start)
        QTest.mouseMove(tabs, end)
        QTest.mouseRelease(tabs, Qt.LeftButton, Qt.NoModifier, end)
        self.app.processEvents()
        self.assertFalse(tabs.isTabVisible(index))
        return self.window.floating[index]

    def test_detach_and_restore_uses_same_chart_and_timer(self):
        p, w = self.hss, self.window
        p.run.click()
        p.chart.place(p.chart.names[0], 0, False)
        shell = self.tear_off(4)
        self.assertIs(p.window(), shell)
        self.assertTrue(w.control.isVisible())
        self.assertTrue(p.isVisible())
        QTest.mouseDClick(p.chart, Qt.LeftButton)
        self.app.processEvents()
        self.assertIn(4, w.floating)
        snapshot = p.chart.snapshot
        self.assertIsNotNone(snapshot)
        QTest.mouseDClick(shell, Qt.LeftButton, Qt.NoModifier, QPoint(4, 4))
        QTest.qWait(20)
        self.assertFalse(w.floating)
        self.assertIs(p.window(), w)
        self.assertIs(p.chart.snapshot, snapshot)
        self.assertTrue(p.timer.isActive())
        self.assertEqual(p.chart.groups, [[p.chart.names[0]]])
        self.assertEqual(w.bar.tabs.currentIndex(), 4)
        self.assertIsNone(w.worker)

    def test_two_floating_panels_keep_tab_order(self):
        w = self.window
        a = self.tear_off(0)
        b = self.tear_off(1)
        self.assertTrue(w.control.isVisible() and w.parameters.isVisible() and w.probe_pages.isVisible())
        w.detach_panel(4, QPoint(50, 50))
        self.assertTrue(w.iap.isVisible())
        w.detach_panel(2, QPoint(50, 50))
        self.assertTrue(w.motor_test.isVisible())
        w.detach_panel(5,QPoint(50,50))
        self.assertEqual(len(w.floating), 5)
        w.floating[5].close()
        w.floating[4].close()
        w.floating[2].close()
        a.close()
        b.close()
        self.app.processEvents()
        self.assertEqual([w.pages.widget(i) for i in range(len(w.panels))], list(w.panels))
        self.assertTrue(all(w.bar.tabs.isTabVisible(i) for i in range(len(w.panels))))
        self.assertFalse(w.floating)
        self.assertIsNone(w.worker)
