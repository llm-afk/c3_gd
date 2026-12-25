"""J-Link traces on a shared seconds axis. Capture and display have separate clocks."""
import math
from dataclasses import dataclass, field
from time import perf_counter

import numpy as np
from PySide6.QtCore import Qt, QLineF, QRectF, Signal, QTimer
from PySide6.QtGui import QColor, QPainter, QPen
from PySide6.QtWidgets import QMenu, QWidget

from .wave_data import Samples, visible_rows
from .wave_render import draw_wave, font, grid_pen, pan_limits, scale_ticks, time_x

COLORS = ("#88dfd2", "#ffa984", "#94b9ff", "#ed95bf", "#c6adff", "#d4df84",
          "#7bd0fa", "#e6c48a", "#c99785", "#9ce59d", "#a9bcca", "#fa8188")
MUTED = "#92a6bb"
TIME_AXIS = 20
RIGHT_PAD = 6
DEFAULT_SPAN = 10.


@dataclass(eq=False)
class Plot:
    """The plot and its vertical scale outlive any individual trace."""
    names: list[str] = field(default_factory=list)
    ids: list[int] = field(default_factory=list)
    fit: bool = True
    manual: tuple[float, float] | None = None
    auto: tuple[float, float, float] | None = None
    _tick_key: tuple | None = None
    ticks: tuple = ()
    margin: int = 0

    def prepare_ticks(self, low, high, height, metrics):
        key = (low, high, max(4, int((height-12)/39)), metrics.fontDpi())
        if key != self._tick_key:
            self.ticks = tuple((y, label if len(label) < 10 else f"{y:.2g}")
                               for y, label in scale_ticks(*key[:3]))
            self.margin = max((metrics.horizontalAdvance(s)+12 for _, s in self.ticks), default=0)
            self._tick_key = key


class Traces(QWidget):
    layout_changed = Signal()

    def __init__(self):
        super().__init__()
        self.setAttribute(Qt.WA_OpaquePaintEvent)
        self.setAcceptDrops(True)
        self.mime_type = f"application/x-wave-field-{id(self):x}"
        self.plots, self.hidden = [Plot()], set()
        self.colors = {}
        self.active = 0
        self.highlighted = None
        self.scroll_area = self.target = None
        self.scroll_timer = QTimer(self, interval=35, timeout=self._scroll_drag)
        self.left = 28
        self.snapshot_start = 0
        self.samples = self.snapshot = None
        self.names = []
        self.visible = []
        self.drag = None
        self.end = 0.
        self.lanes = []
        self.span = DEFAULT_SPAN
        self.tick_font = font("Consolas", 12)
        self.name_font = font("Microsoft YaHei UI", 12, True)

    @property
    def groups(self):
        return [plot.names for plot in self.plots]

    def configure(self, names):
        self.names = list(names)
        self.colors = {name: color for name, color in self.colors.items() if name in self.names}
        free = (c for c in COLORS if c not in self.colors.values())
        for name in self.names:
            if name not in self.colors:
                self.colors[name] = next(free)
        self.samples = Samples(len(names)+1)
        self._sync_plots()
        self.resume()

    def deselect(self, name):
        # Drop the sample column without resetting the other traces or the time axis.
        if name not in self.names:
            return
        column = self.names.index(name)+1
        self.names.remove(name)
        self.colors.pop(name)
        self.samples = self.samples.without_channel(column-1)
        if self.snapshot is not None:
            self.snapshot = np.delete(self.snapshot, column, axis=1)
        self._sync_plots()

    def _sync_plots(self):
        self.active = min(max(0, self.active), len(self.plots)-1)
        self.hidden.intersection_update(self.names)
        if self.highlighted not in self.names:
            self.highlighted = None
        self.visible = []
        for plot in self.plots:
            plot.names = [n for n in plot.names if n in self.names]
            ids = [self.names.index(n) for n in plot.names if n not in self.hidden]
            if ids != plot.ids:
                plot.fit = True
            plot.ids = ids
            self.visible.extend(ids)
        self.lanes.clear()
        self.drag = None
        self.setMinimumHeight(125 * len(self.plots) + TIME_AXIS)
        self.layout_changed.emit()
        self.update()

    def remove_plot(self, plot):
        if plot not in self.plots:
            return
        self.active = self.plots.index(plot)
        self.plots.remove(plot)
        if not self.plots:
            self.plots.append(Plot())
            self.left = 28
        self._sync_plots()
        QTimer.singleShot(0, self._show_active)

    def contextMenuEvent(self, event):
        if not 0 <= event.pos().y() < self.height() - TIME_AXIS:
            event.ignore()
            return
        self._select_at(event.pos())
        plot = self.plots[self.active]
        menu = QMenu(self)
        menu.setAttribute(Qt.WA_DeleteOnClose)
        action = menu.addAction("删除此分图")
        action.triggered.connect(lambda: self.remove_plot(plot))
        menu.popup(event.globalPos())
        event.accept()

    def _show_active(self):
        if self.scroll_area and self.active >= 0:
            y = round((self.active + .5) * self._lane_height())
            self.scroll_area.ensureVisible(1, y, 0, 60)

    def _select_at(self, pos):
        if 0 <= pos.y() < self.height()-TIME_AXIS:
            selected = min(len(self.plots)-1, int(pos.y()/self._lane_height()))
            self.active = selected

    def highlight(self, name):
        if name in self.names:
            self.highlighted = None if self.highlighted == name else name
            self.layout_changed.emit()
            self.update()

    def toggle_field(self, name):
        if name in self.names:
            self.hidden.symmetric_difference_update([name])
            self._sync_plots()

    def place(self, name, index, insert):
        if name not in self.names or not 0 <= index < len(self.plots) + int(insert):
            return
        self.active = index
        if insert:
            self.plots.insert(index, Plot())
        target = self.plots[index]
        if name not in target.names:
            for plot in self.plots:
                if name in plot.names:
                    plot.names.remove(name)
            target.names.append(name)
        self._sync_plots()
        QTimer.singleShot(0, self._show_active)

    def _lane_height(self):
        return (self.height()-TIME_AXIS) / max(1, len(self.plots))

    def _drop_target(self, y):
        step = self._lane_height()
        slot = min(len(self.plots)-1, max(0, int(y/step)))
        edge = min(len(self.plots), max(0, round(y/step)))
        if abs(y-edge*step) <= min(18, step*.13) or y >= len(self.plots)*step:
            return edge, True
        return slot, False

    def _drag_name(self, event):
        mime = event.mimeData()
        if not mime.hasFormat(self.mime_type):
            return None
        name = bytes(mime.data(self.mime_type)).decode("utf8", errors="replace")
        return name if name in self.names else None

    def dragEnterEvent(self, event):
        self.dragMoveEvent(event)

    def dragMoveEvent(self, event):
        if not self._drag_name(event):
            event.ignore()
            return
        event.acceptProposedAction()
        y = event.position().y()
        self._set_drop_target(y)
        if self.scroll_area:
            self.drag_y = y - self.scroll_area.verticalScrollBar().value()
            if not self.scroll_timer.isActive():
                self.scroll_timer.start()

    def _set_drop_target(self, y):
        target = self._drop_target(y)
        if target != self.target:
            self.target = target
            self.update()

    def _scroll_drag(self):
        bar = self.scroll_area.verticalScrollBar()
        h = self.scroll_area.viewport().height()
        step = -14 if self.drag_y < 24 else 14 if self.drag_y > h - 24 else 0
        if step and bar.maximum():
            bar.setValue(bar.value()+step)
            self._set_drop_target(self.drag_y+bar.value())

    def _clear_drop(self):
        self.scroll_timer.stop()
        self.target = None
        self.update()

    def dragLeaveEvent(self, event):
        self._clear_drop()
        event.accept()

    def dropEvent(self, event):
        self._clear_drop()
        name = self._drag_name(event)
        if name:
            self.place(name, *self._drop_target(event.position().y()))
            event.acceptProposedAction()
        else:
            event.ignore()

    def rows(self):
        if self.snapshot is not None:
            return self.snapshot
        return self.samples.view() if self.samples else np.empty((0,1))

    def append(self, data):
        self.samples.append(data)
        if self.snapshot is None:
            self.end = data[-1,0]
            self.update()

    def reset_time(self):
        self.span = DEFAULT_SPAN
        rows = self.rows()
        self.end = rows[-1,0] if len(rows) else 0.
        self.update()

    def pause(self):
        if self.snapshot is None and self.samples and self.samples.size:
            self.snapshot = self.samples.view().copy(order="F")
            self.snapshot_start = self.samples.written - self.samples.size

    def resume(self):
        self.snapshot = self.drag = None
        self.left = 28
        for plot in self.plots:
            plot.manual = plot.auto = None
        self.reset_time()

    def set_window(self, end, span):
        # Restrict only to a representable interval, irrespective of the buffer.
        start = end - span
        if (math.isfinite(start) and math.isfinite(end)
                and span > max(math.ulp(start), math.ulp(end)) * max(1, self.width())):
            self.end = end
            self.span = span

    def _lane(self, point):
        return next((lane for lane in self.lanes
                     if lane[0].top() <= point.y() <= lane[0].bottom()), None)

    def _update_vertical(self, rect):
        # The time axis and other lanes keep their geometry during a Y-only gesture.
        top = math.floor(rect.top())-10
        self.update(0, top, self.width(), math.ceil(rect.bottom())+10-top)

    def wheelEvent(self, event):
        if not len(self.rows()):
            event.ignore()
            return
        self.pause()
        event.accept()
        pt = event.position()
        factor = .8 ** max(-8, min(8, event.angleDelta().y()/120))
        lane = self._lane(pt)
        if lane and (pt.x() < self.left or event.modifiers() & Qt.ControlModifier):
            rect, plot, lo, hi = lane
            pivot = lo+(rect.bottom()-pt.y())/rect.height()*(hi-lo)
            if 1e-12 < (hi-lo)*factor < 1e100 and (hi-lo)*factor > abs(pivot)*1e-12:
                plot.manual = (pivot+(lo-pivot)*factor, pivot+(hi-pivot)*factor)
            self._update_vertical(rect)
        else:
            span = self.span * factor
            f = min(1., max(0., (pt.x()-self.left)/max(1,self.width()-self.left-RIGHT_PAD)))
            self.set_window(self.end + (span-self.span)*(1-f), span)
            self.update()

    def mouseDoubleClickEvent(self, event):
        if event.button() == Qt.LeftButton:
            event.accept()
            self.drag = None
            pos = event.position()
            lane = self._lane(pos)
            if pos.y() >= self.height()-TIME_AXIS:
                self.reset_time()
            elif lane and pos.x() < self.left:
                lane[1].manual = lane[1].auto = None
                self.update()
            else:
                self.resume() if self.snapshot is not None else self.pause()

    def mousePressEvent(self, event):
        if event.button() == Qt.LeftButton:
            self._select_at(event.position())
            if not len(self.rows()):
                return
            pos = event.position()
            lane = self._lane(pos)
            only_y = bool(lane and (pos.x() < self.left or event.modifiers() & Qt.ControlModifier))
            self.drag = (pos, self.end, lane, only_y)
            self.setCursor(Qt.ClosedHandCursor)
            event.accept()

    def mouseMoveEvent(self, event):
        if not self.drag:
            return
        start, end, lane, only_y = self.drag
        delta = event.position() - start
        if self.snapshot is None and delta.manhattanLength() < 2:
            return
        self.pause()
        if lane:
            rect, plot, lo, hi = lane
            plot.manual = pan_limits((lo, hi), delta.y(), rect.height())
        if lane and (only_y or (delta.x() == 0 and self.end == end)):
            self._update_vertical(lane[0])
            return
        if not only_y:
            width = lane[0].width() if lane else max(1, self.width()-self.left-RIGHT_PAD)
            self.set_window(end-delta.x()*self.span/width, self.span)
        self.update()
        event.accept()

    def mouseReleaseEvent(self, event):
        self.drag = None
        self.unsetCursor()

    def _range(self, plot, data):
        if plot.manual is not None:
            return plot.manual
        extrema = []
        for y in data:
            if not np.isfinite(y).all():
                y = y[np.isfinite(y)]
            if y.size:
                extrema.append((float(y.min()), float(y.max())))
        if not extrema:
            return plot.auto[:2] if plot.auto is not None else (-1., 1.)
        low = min(m[0] for m in extrema)
        high = max(m[1] for m in extrema)
        margin = max((high-low)*.04, abs(high)*1e-6, 1e-8)
        if high == low:
            margin = max(abs(high)*.05, .01)
        now = perf_counter()
        if plot.auto is not None and not plot.fit:
            lo, hi, changed = plot.auto
            if lo <= low and high <= hi and (self.snapshot is not None or now-changed < 1.0
                                              or high-low > (hi-lo)*.81):
                return lo, hi
        plot.fit = False
        plot.auto = (low-margin, high+margin, now)
        return low-margin, high+margin

    def paintEvent(self, event):
        p = QPainter(self)
        try:
            self._draw(p, event.rect())
            if self.target is not None:
                self._highlight(p)
        finally:
            p.end()

    def _highlight(self, p):
        i, insert = self.target
        height = self._lane_height()
        w = self.width()
        p.setRenderHint(QPainter.Antialiasing)
        p.setPen(QPen(QColor("#80dad0"), 1.5))
        if not insert:
            rect = QRectF(5, i*height+3, w-10, height-6)
            p.setBrush(QColor(101,216,202,22))
            p.drawRoundedRect(rect, 5, 5)
            return
        y = max(2, round(i*height))
        p.drawLine(9, y, w-9, y)
        cy = max(16, y)
        tag = QRectF((w-94)*.5, cy-13, 94, 26)
        p.setBrush(QColor("#17393f"))
        p.drawRoundedRect(tag, 5, 5)
        p.setPen(QColor("#b3f4ee"))
        p.setFont(self.name_font)
        p.drawText(tag, Qt.AlignCenter, "新建分图")

    def _prepare_lanes(self, start, height, metrics):
        """Resolve visible samples and labels before fixing the shared X geometry."""
        rows = self.rows()
        begin, data = visible_rows(rows, start, self.end)
        base = self.snapshot_start if self.snapshot is not None else self.samples.written - self.samples.size
        clip = self.visibleRegion().boundingRect()
        lanes = []
        pixels = max(1, self.width()-self.left-RIGHT_PAD)
        for k, plot in enumerate(self.plots):
            top = k * height
            if not clip.isEmpty() and (top + height < clip.top() or top > clip.bottom()):
                continue
            traces = {i: self.samples.project(i, data, pixels, base+begin) for i in plot.ids}
            low, high = self._range(plot, (y for _, y in traces.values()))
            plot.prepare_ticks(low, high, height, metrics)
            self.left = max(self.left, plot.margin)
            lanes.append((k, plot, low, high, traces))
        return lanes

    def _draw(self, p, dirty):
        p.fillRect(self.rect(), QColor("#11161e"))
        p.setFont(self.tick_font)
        w, h = self.width(), self.height()
        height = self._lane_height()
        start = self.end-self.span
        metrics = p.fontMetrics()
        previous_left = self.left
        lanes = self._prepare_lanes(start, height, metrics)
        if previous_left != self.left and not dirty.contains(self.rect()):
            # A wider label also moves the other lanes and the time axis.
            self.update()
        left, width = self.left, max(1, w-self.left-RIGHT_PAD)
        units, suffix = (1e6, "µs") if self.span < .002 else (1000, "ms") if self.span < 1 else (1, "s")
        # For a narrow view use an offset so labels stay short and distinct.
        origin = 0.
        if abs(start) > self.span*100000:
            origin = start
            p.setPen(QColor(MUTED))
            p.drawText(3, h-TIME_AXIS, 100, TIME_AXIS, Qt.AlignVCenter, f"{origin:.5g}s")
        axis = (start, self.span, left, width, self.devicePixelRatioF())
        ticks = [(time_x(t/units + origin, *axis), text) for t,text in
                 scale_ticks((start-origin)*units,(self.end-origin)*units,max(2,width//84))]
        p.setRenderHint(QPainter.Antialiasing, False)
        self.lanes.clear()
        for k, plot, low, high, traces in lanes:
            top = k*height
            rect = QRectF(left,top+6,width,max(8,height-12))
            self.lanes.append((rect, plot, low, high))
            if dirty.bottom() >= rect.top()-11 and dirty.top() <= rect.bottom()+11:
                p.setPen(grid_pen("#202c38"))
                for xx,_ in ticks:
                    p.drawLine(QLineF(xx, rect.top(), xx, rect.bottom()))
                for yy, text in plot.ticks:
                    y = rect.bottom()-(yy-low)/(high-low)*rect.height()
                    p.setPen(grid_pen("#344555" if yy == 0 else "#202c38"))
                    p.drawLine(QLineF(left, y, left+width, y))
                    p.setPen(QColor(MUTED))
                    p.drawText(QRectF(0,y-10,left-7,20),Qt.AlignRight|Qt.AlignVCenter,
                               text)
                if plot.ids and dirty.intersects(rect.toAlignedRect()):
                    self._draw_curves(p, plot, traces, rect, axis, low, high)
            if k:
                p.setPen(grid_pen("#485b70"))
                p.drawLine(0,int(top),w,int(top))
        p.setPen(QColor(MUTED))
        for xx, text in ticks:
            half = metrics.horizontalAdvance(text)/2
            if xx+half < w-28 and xx-half >= (85 if origin else 1):
                p.drawText(QRectF(xx-45,h-TIME_AXIS,90,TIME_AXIS), Qt.AlignCenter, text)
        p.drawText(QRectF(w-34,h-TIME_AXIS,28,TIME_AXIS),Qt.AlignRight|Qt.AlignVCenter,suffix)

    def _draw_curves(self, p, plot, traces, rect, axis, low, high):
        p.save()
        p.setClipRect(rect)
        # Draw the selected curve last, even when several traces coincide.
        order = plot.ids
        if self.highlighted in plot.names:
            order = sorted(order, key=lambda i: self.names[i] == self.highlighted)
        for i in order:
            times, yy = traces[i]
            if len(times) < 2:
                continue
            xx = time_x(times, *axis)
            sy = rect.bottom()-(yy-low)*(rect.height()/(high-low))
            finite = np.isfinite(sy).all()
            if finite:
                np.clip(sy, -10000., self.height()+10000., out=sy)
            name = self.names[i]
            draw_wave(p, xx, sy, self.colors[name], highlighted=name == self.highlighted,
                      finite=finite)
        p.restore()
