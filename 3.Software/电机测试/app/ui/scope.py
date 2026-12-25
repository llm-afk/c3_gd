"""Three linked motor plots with a common sample clock and pause snapshot."""
import numpy as np
from PySide6.QtCore import Qt, QRectF, QPointF
from PySide6.QtWidgets import QWidget
from PySide6.QtGui import QPainter, QColor
from time import perf_counter

from .timeline import CAP, HZ, LIVE_SPAN, Timeline
from .wave_render import (ACTUAL, BG, TARGET, draw_wave, font, grid_pen,
                          pan_limits, scale_ticks, time_x)

UNITS = ('rad', 'rad/s', 'N·m')


class Scope(QWidget):
    def __init__(self, clock, name, index, parent):
        super().__init__(parent)
        self.clock, self.index, self.name = clock, index, name
        self.unit = UNITS[index]
        self.setMinimumHeight(76)
        self.setFocusPolicy(Qt.StrongFocus)
        self.setAttribute(Qt.WA_OpaquePaintEvent)
        self.yrange = self.shrink = self.drag = None
        self.t = np.empty(0)
        self.xrange = (-LIVE_SPAN, 0.)
        self.was_paused = False
        self.title = font("Microsoft YaHei UI", 14, True)
        self.caption = font("Microsoft YaHei UI", 12)
        self.ticks = font("Consolas", 12)

    def plot_rect(self):
        if self.height()<140:
            return QRectF(55, 27, max(1,self.width()-68), max(1,self.height()-51))
        return QRectF(62, 44, max(1, self.width()-81), max(1, self.height()-74))

    def wheelEvent(self, event):
        clock = self.clock
        event.accept()
        if not clock.paused:
            return
        area = self.plot_rect()
        factor = .8**(event.angleDelta().y()/120)
        if event.modifiers() & Qt.ControlModifier:
            if self.yrange:
                lo, hi = clock.manual_y.get(self.index, self.yrange)
                frac = min(1., max(0., (area.bottom()-event.position().y())/area.height()))
                pivot = lo + frac*(hi-lo)
                span = max(1e-8, abs(pivot)*1e-10, min(1e12, (hi-lo)*factor))
                clock.manual_y[self.index] = pivot-frac*span, pivot+(1-frac)*span
                clock.dirty = True
            return
        fraction = min(1., max(0., (event.position().x()-area.left())/area.width()))
        span = min(CAP/HZ, max(.002, clock.span * factor))
        clock.set_range(span, clock.end+(1-fraction)*(span-clock.span))
        event.accept()

    def mouseDoubleClickEvent(self, event):
        if event.button() == Qt.LeftButton:
            self.clock.toggle_pause()
            self.drag = None
            event.accept()

    def mousePressEvent(self, event):
        if self.clock.paused and event.button() in (Qt.LeftButton, Qt.RightButton):
            pos = event.position()
            area = self.plot_rect()
            only_y = bool(event.modifiers() & Qt.ControlModifier) or pos.x() < area.left()
            vertical = self.yrange if only_y or (area.contains(pos) and event.button() == Qt.LeftButton) else None
            self.drag = (pos, self.clock.end, vertical, only_y)
            self.setCursor(Qt.ClosedHandCursor)
            event.accept()

    def mouseMoveEvent(self, event):
        if self.drag and self.clock.paused:
            start, end, vertical, only_y = self.drag
            area = self.plot_rect()
            delta = event.position() - start
            if vertical:
                self.clock.manual_y[self.index] = pan_limits(vertical, delta.y(), area.height())
                self.clock.dirty = True
            if not only_y:
                span = self.clock.span
                self.clock.set_range(span, end-delta.x()*span/area.width())
            event.accept()

    def mouseReleaseEvent(self, event):
        self.drag = None
        self.unsetCursor()

    def paint_samples(self, t, rows):
        self.xrange = self.clock.end-self.clock.span, self.clock.end
        self.t = t
        self.ref, self.fb = rows[:,self.index], rows[:,self.index+3]
        if len(t):
            # One pass per bound serves both autoranging and exact flat-line detection.
            self.ref_bounds = self.ref.min(), self.ref.max()
            self.fb_bounds = self.fb.min(), self.fb.max()
        now = perf_counter()
        if self.was_paused and not self.clock.paused:
            self.yrange = self.shrink = None
        self.was_paused = self.clock.paused
        if self.index in self.clock.manual_y:
            self.yrange = self.clock.manual_y[self.index]
            self.shrink = None
        elif self.clock.paused and self.yrange is not None:
            # Hold the displayed scale during pause, including time zoom/pan.
            self.shrink = None
        elif len(t):
            lo = float(min(self.ref_bounds[0], self.fb_bounds[0]))
            hi = float(max(self.ref_bounds[1], self.fb_bounds[1]))
            mid, half = (lo+hi)/2, max(.001, (hi-lo)/1.4)
            # Bipolar feedback keeps zero fixed even when the extrema are asymmetric.
            if lo < 0 < hi:
                mid, half = 0., max(.001, max(-lo, hi)/.7)
            limits = mid-half, mid+half
            if self.yrange is None or lo < self.yrange[0] or hi > self.yrange[1] or (
                    lo < 0 < hi and self.yrange[0] != -self.yrange[1]):
                self.yrange, self.shrink = limits, None
            elif half*2 < .75*(self.yrange[1]-self.yrange[0]):
                if self.shrink is None:
                    self.shrink = now
                elif now-self.shrink >= (.12 if half*2 < .4*(self.yrange[1]-self.yrange[0]) else .6):
                    self.yrange, self.shrink = limits, None
            else:
                self.shrink = None
        else:
            self.yrange, self.shrink = None, None
        self.update()

    def header(self, p):
        p.setPen(Qt.NoPen)
        p.setBrush(QColor(ACTUAL))
        p.save()
        if self.height()<140:
            p.translate(-6,-7)
        p.drawRoundedRect(QRectF(16,13,4,15),2,2)
        p.setFont(self.title)
        p.setPen(QColor('#edf3fa'))
        p.drawText(29,26,self.name)
        p.setFont(self.ticks)
        p.setPen(QColor('#94a7bc'))
        p.drawText(69,25,self.unit)
        p.restore()

    def screen_x(self, seconds, area):
        left, right = self.xrange
        return time_x(seconds, left, right-left, area.left(), area.width(), self.devicePixelRatioF())

    def grid(self, p, area):
        p.setFont(self.ticks)
        x0,x1 = self.xrange
        y0,y1 = self.yrange or (-1.,1.)
        p.setRenderHint(QPainter.Antialiasing,False)
        for value,label in scale_ticks(y0,y1,max(2,round(area.height()/32))):
            y = area.bottom() - (value-y0)*area.height()/(y1-y0)
            p.setPen(grid_pen('#364757' if value==0 else '#23303d'))
            p.drawLine(QPointF(area.left(),y),QPointF(area.right(),y))
            p.setPen(QColor('#95a7bc'))
            p.drawText(QRectF(2,y-10,50,20),Qt.AlignRight|Qt.AlignVCenter,label)
        for value,label in scale_ticks(x0,x1,max(3,int(area.width()/62))):
            x = self.screen_x(value, area)
            p.setPen(grid_pen('#202b37'))
            p.drawLine(QPointF(x,area.top()),QPointF(x,area.bottom()))
            if x<area.right()-23:
                p.setPen(QColor('#93a4ba'))
                p.drawText(QRectF(x-28,area.bottom()+3,56,21),Qt.AlignCenter,label)
        p.setPen(QColor('#93a4ba'))
        p.drawText(int(area.right())-5,self.height()-12,'s')

    def trace(self, p, area, x, values, color, bounds=None):
        y0,y1 = self.yrange
        scale = area.height()/(y1-y0)
        def screen(v):
            return area.bottom()-(v-y0)*scale
        # Only collapse an exactly constant trace. Every other sample is a vertex.
        lo, hi = bounds if bounds is not None else (values.min(), values.max())
        if len(values)>1 and lo == hi:
            xx, yy = x[[0,-1]], screen(values[[0,-1]])
        else:
            xx, yy = x, screen(values)
        # Non-finite PDO motion is rejected by the codec before publication.
        draw_wave(p, xx, yy, color)

    def paintEvent(self, event):
        with QPainter(self) as p:
            p.fillRect(self.rect(),QColor('#090a0c'))
            p.setRenderHint(QPainter.Antialiasing)
            p.setPen(QColor('#263240'))
            p.setBrush(QColor(BG))
            p.drawRoundedRect(QRectF(self.rect()).adjusted(.5,.5,-.5,-.5),8,8)
            p.setBrush(Qt.NoBrush)
            self.header(p)
            p.setBrush(Qt.NoBrush)
            area = self.plot_rect()
            self.grid(p,area)
            if not len(self.t):
                p.setPen(QColor('#8296ab'))
                p.setFont(self.caption)
                p.drawText(area,Qt.AlignCenter,'暂无数据')
                return
            p.setClipRect(area.adjusted(-4,-3,4,3))
            x = self.screen_x(self.t, area)
            self.trace(p,area,x,self.fb,ACTUAL,self.fb_bounds)
            p.setBrush(Qt.NoBrush)
            self.trace(p,area,x,self.ref,TARGET,self.ref_bounds)


def render_linked(scopes):
    clock = scopes[0].clock
    pending = scopes if clock.dirty else [s for s in scopes if s.shrink is not None]
    if not pending:
        return
    t, rows = clock.visible()
    for scope in pending:
        scope.paint_samples(t, rows)
    clock.dirty = False
