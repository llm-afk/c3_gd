"""Common waveform styling, pixel geometry and path drawing for the desktop UI."""
import math
from functools import lru_cache

import numpy as np
from shiboken6 import VoidPtr
from PySide6.QtCore import Qt
from PySide6.QtGui import QPainter, QPen, QColor, QFont, QPolygonF


@lru_cache(maxsize=128)
def scale_ticks(low, high, count):
    step = (high-low)/count
    base = 10**math.floor(math.log10(step))
    step = next(n*base for n in (1, 2, 2.5, 5, 10) if n*base >= step)
    precision = max(0, -int(math.floor(math.log10(step))))
    if round(step, precision) != step:
        precision += 1
    return tuple((k*step, f"{k*step:.{precision}f}")
                 for k in range(math.ceil(low/step), math.floor(high/step)+1))


def font(face, pixels, bold=False):
    f = QFont(face)
    f.setPixelSize(pixels)
    if bold:
        f.setWeight(QFont.DemiBold)
    return f


BG = '#11161e'
TARGET = '#ff535e'
ACTUAL = '#92dcd8'


@lru_cache(maxsize=12)
def grid_pen(color):
    """One physical pixel, including at fractional Windows display scales."""
    return QPen(QColor(color), 0)


def time_x(seconds, start, span, left, width, dpr):
    """Translate the whole viewport by whole device pixels, keeping sample spacing."""
    scale = width / span
    offset = start * scale * dpr
    # Work relative to start so narrow views retain precision at large times.
    phase = (offset - round(offset)) / dpr
    return (seconds - start) * scale + (left + phase)


@lru_cache(maxsize=48)
def stroke(color, highlighted=False):
    """One thin stroke on every screen. Never mutate the cached pens."""
    tint = QColor(color)
    if highlighted:
        tint = tint.lighter(124)
    tint.setAlpha(246 if highlighted else 180 if color == ACTUAL else 214)
    pen = QPen(tint, 1.0 if highlighted else .92, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin)
    # A wide, scaled Qt stroke is particularly costly on dense, noisy paths.
    pen.setCosmetic(True)
    return pen


def _polyline(x, y):
    """Fill Qt-owned QPointF storage once. No Python point loop or intermediate path."""
    line = QPolygonF()
    line.resize(len(x))
    # On desktop Qt 6 QPointF is two doubles. Keep this writable view local,
    # and never resize the line or detach its storage while filling it.
    address = VoidPtr(line.data(), len(x) * 2 * np.dtype(np.float64).itemsize, True)
    points = np.frombuffer(address, dtype=np.float64).reshape(-1, 2)
    points[:, 0] = x
    points[:, 1] = y
    return line


def draw_wave(painter, x, y, color, *, highlighted=False, finite=True):
    if len(x) < 2:
        return
    painter.setRenderHint(QPainter.Antialiasing, True)
    painter.setPen(stroke(color, highlighted))
    if finite:
        painter.drawPolyline(_polyline(x, y))
        return
    # Keep gaps in the data. Never connect samples on either side of a NaN.
    valid = np.isfinite(x) & np.isfinite(y)
    edges = np.flatnonzero(np.diff(valid, prepend=False, append=False))
    for first, stop in edges.reshape(-1, 2):
        if stop - first >= 2:
            painter.drawPolyline(_polyline(x[first:stop], y[first:stop]))


def pan_limits(limits, delta_pixels, height):
    low, high = limits
    shift = delta_pixels * (high-low) / max(1, height)
    return low + shift, high + shift
