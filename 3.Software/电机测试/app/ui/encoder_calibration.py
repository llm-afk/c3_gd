"""Encoder calibration page (A/B simultaneous only), integrated in MotorTest.

The page is J-Link-only: it does not use the CAN link or its online state.
The window may release an online CAN worker before calibration because the
fixture replaces the MCU firmware over SWD while the run is active.
"""
import datetime
import multiprocessing as mp
import os
import queue
import time
from collections import deque
from pathlib import Path
from math import log

import numpy as np
from PySide6 import QtWidgets as W
from PySide6.QtCore import Qt, QTimer, Signal
from PySide6.QtGui import QColor, QPainter, QPainterPath, QPen
from matplotlib import rcParams
from matplotlib.figure import Figure
from matplotlib.backends.backend_qtagg import FigureCanvasQTAgg as FigureCanvas

from app.encoder_calibration.station import (
    DEFAULT_PROFILE, CalibrationFailed, PendingRestore, HERE, hardware,
    profile_text,
)
from app.encoder_calibration.curves import Turns, Spectrum


LANE_COLORS = ("#75dbcf", "#ffa477", "#91b4ff")
INK = "#e3e6eb"
MUTED = "#9fb1c5"
GRID = "#27313d"
BG = "#121418"
rcParams["font.family"] = "Microsoft YaHei"
rcParams["axes.unicode_minus"] = False


class SharedGate:
    """Small shared-memory gate between the Qt page and calibration worker."""
    def __init__(self):
        self.v = mp.Value("i", 0)
        self.r = mp.Value("i", 0)
        self.d = mp.Value("i", 0)

    decision = property(lambda self: self.d.value,
                        lambda self, x: setattr(self.d, "value", x))
    valid = property(lambda self: self.v.value,
                     lambda self, x: setattr(self.v, "value", x))
    request = property(lambda self: self.r.value,
                       lambda self, x: setattr(self.r, "value", x))


def calibration_worker(path, stop, gate, events, recovery):
    def show(k, v):
        events.put((k, v))

    def say(msg):
        with (path / "run.log").open("a", encoding="utf8") as f:
            f.write(time.strftime("%H:%M:%S ") + msg + "\n")
        show("note", msg)

    try:
        hardware(path, say, stop, gate or False, show, recovery)
    except PendingRestore as exc:
        show("pending", (exc.folder, exc.uid))
    except CalibrationFailed:
        show("failed", None)
    except Exception as exc:
        show("error", str(exc))
        with (path / "run.log").open("a", encoding="utf8") as log:
            print(time.strftime("%H:%M:%S"), "异常", str(exc), file=log)
    finally:
        show("end", None)


def ntc(raw, beta):
    if beta == 3950 and raw >= 4000:
        return None
    if 16 <= raw <= 4079:
        return 1 / (1 / 298.15 + log(raw / (4095 - raw)) / beta) - 273.15
    return None


class LiveWave(W.QWidget):
    """Real-time single-turn A/B/C angle and temperature waveforms.

    Mirrors the standalone fixture's bottom strip: 3 seconds at 10 kHz for
    single-turn angle, 60 seconds for motor/driver board temperature.
    """
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setFixedHeight(124)
        self.setSizePolicy(W.QSizePolicy.Expanding, W.QSizePolicy.Fixed)
        self.reset()

    def reset(self):
        self.angle = []
        self.samples = np.empty((0, 4))
        self.temps = deque(maxlen=650)
        self.update()

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self.update()

    def update_data(self, ts, motor, driver, part):
        self.temps.append((ts, ntc(motor, 3950), ntc(driver, 3900)))
        m = np.frombuffer(part, dtype="<u2").reshape(-1, 10)
        if len(m):
            vals = m[:, 5:8].astype(float) * 360 / 65536
            vals[(m[:, 8, None] & [1, 2, 4]) == 0] = np.nan
            t = np.frombuffer(part, "<u4")[::5] / 1e6
            self.samples = np.concatenate(
                [self.samples, np.column_stack((t, vals))])[-30000:]
            n = len(self.samples)
            stride = max(1, n // max(300, self.width() // 2))
            v = self.samples[:n // stride * stride, 1:].reshape(-1, stride, 3)
            left = np.arange(len(v))[:, None] * stride
            indices = np.unique(np.concatenate(
                [left, left + stride - 1, left + v.argmin(1), left + v.argmax(1)], axis=1))
            self.angle = [
                [None if a != a else a for a in row]
                for row in self.samples[np.union1d(indices, [n - 1])].tolist()
            ]
        self.update()

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), QColor(BG))
        w = self.width() / 2
        h = self.height()
        if w < 180 or h < 108:
            p.end()
            return

        def label(x, y, s, color="#9fb1c5", align="w"):
            p.setPen(QColor(color))
            fm = p.fontMetrics()
            if align == "e":
                x -= fm.horizontalAdvance(s)
            elif align == "center":
                x -= fm.horizontalAdvance(s) / 2
            p.drawText(int(x), int(y), s)

        for j, (data, names, colors, unit, span) in enumerate((
                (self.angle, ("ABC"), LANE_COLORS, "°", 3),
                (self.temps, ("电机", "驱动板"), ("#ff9d7a", "#80b7ff"), "℃", 60))):
            x0 = j * w + 49
            x1 = (j + 1) * w - 20
            y0 = 32
            y1 = h - 24
            label(j * w + 14, 18, ("单圈角度 · 10 kHz", "温度 · 60 s")[j])
            for i, name in enumerate(names):
                val = data[-1][i + 1] if data else None
                label(j * w + 132 + i * (w - 146) / len(names), 18,
                      name + " " + ("--" if val is None else f"{val:.1f}{unit}"),
                      colors[i])
            lo, hi = 0, 360
            if j:
                vals = [v for row in data for v in row[1:] if v is not None]
                lo = min([20] + vals) // 5 * 5
                hi = max(lo + 15, (max([30] + vals) // 5 + 1) * 5)
            end = data[-1][0] if data else 0
            for k in range(4):
                y = y1 - (y1 - y0) * k / 3
                p.setPen(QColor(GRID))
                p.drawLine(int(x0), int(y), int(x1), int(y))
                label(x0 - 5, y + 4, f"{lo + (hi - lo) * k / 3:.0f}", align="e")
                label(x0 + (x1 - x0) * k / 3, y1 + 15,
                      f"{(k - 3) * span // 3} s" if k < 3 else "最新",
                      align="center")
            for i in range(len(names)):
                path = None
                last = None
                pen = QPen(QColor(colors[i]), 1.4)
                for row in data:
                    t, v = row[0], row[i + 1]
                    if t < end - span:
                        continue
                    gap = (v is None or
                           (last is not None and
                            (t - last[0] > (.35 if j else .012) or
                             (not j and abs(v - last[1]) > 180))))
                    if gap:
                        # A wrap is a new polyline segment: draw the completed
                        # segment before starting the next one (do not discard it).
                        if path is not None:
                            p.setPen(pen)
                            p.drawPath(path)
                        path = None
                    if v is None:
                        continue
                    x = x1 + (t - end) * (x1 - x0) / span
                    y = y1 - (v - lo) * (y1 - y0) / (hi - lo)
                    if path is None:
                        path = QPainterPath()
                        path.moveTo(x, y)
                    else:
                        path.lineTo(x, y)
                    last = (t, v)
                if path is not None:
                    p.setPen(pen)
                    p.drawPath(path)
        p.end()


class EncoderCalibrationPage(W.QWidget):
    finished = Signal()

    STYLE = """
    QLabel#ecTitle {font-size:20px;font-weight:700;color:#f1f5fb;}
    QLabel#ecHint {color:#9fb1c5;}
    QFrame#ecBanner {background:#172725;border:1px solid #2b514c;border-radius:7px;}
    QFrame#ecBanner QLabel {color:#a1e6e1;font-weight:600;}
    QPushButton#ecPrimary {background:#1b5e59;border-color:#2d8c84;color:#ecfffd;font-weight:600;padding:7px 16px;}
    QPushButton#ecPrimary:hover {background:#24756f;}
    QPushButton#ecStop {background:#51272a;border-color:#7d4145;color:#ffb8b3;padding:7px 12px;}
    QPushButton#ecStop:hover {background:#692e32;}
    QPushButton#ecPrimary:disabled, QPushButton#ecStop:disabled
        {background:#1c2229;border-color:#2a3139;color:#6f7c8c;}
    """

    def __init__(self, release_can=None, parent=None):
        super().__init__(parent)
        self.setStyleSheet(self.STYLE)
        self.release_can = release_can
        # Create multiprocessing primitives lazily on the first real
        # calibration, not merely when the main window is constructed.
        self.events = None
        self.stop = None
        self.gate = None
        self.proc = None
        self.busy = False
        self.external_busy = False
        self.pending = None
        self.path = None
        self.identity = ""
        self.outcome = ""
        self.ab_result = ""
        self.restored = False
        self.success = False
        self.mtp_result = ""
        self.mtp_window = None
        self.mtp_deadline = 0.0
        self.plots = {0: Turns(0), 1: Turns(1)}
        self.marked = set()
        self._closing = False
        self._build()
        self.timer = QTimer(self)
        self.timer.setInterval(50)
        self.timer.timeout.connect(self.poll)
        self.timer.start()

    # ---------- layout ----------
    def _build(self):
        root = W.QVBoxLayout(self)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(8)

        top = W.QHBoxLayout()
        title_box = W.QVBoxLayout()
        title = W.QLabel("编码器校准")
        title.setObjectName("ecTitle")
        title_box.addWidget(title)
        hint = W.QLabel("A / U2 + B / U1 同时校准 · C 仅监测 · J-Link / RTT 工装")
        hint.setObjectName("ecHint")
        title_box.addWidget(hint)
        top.addLayout(title_box)
        top.addStretch()
        self.logs_btn = W.QPushButton("打开记录")
        self.logs_btn.clicked.connect(self.open_records)
        top.addWidget(self.logs_btn)
        self.restore_btn = W.QPushButton("恢复原始 Flash")
        self.restore_btn.clicked.connect(self.restore)
        top.addWidget(self.restore_btn)
        self.stop_btn = W.QPushButton("请求停止")
        self.stop_btn.setObjectName("ecStop")
        self.stop_btn.clicked.connect(self.request_stop)
        self.stop_btn.setEnabled(False)
        top.addWidget(self.stop_btn)
        self.go = W.QPushButton("连接检测")
        self.go.setObjectName("ecPrimary")
        self.go.setMinimumWidth(128)
        self.go.clicked.connect(self.go_clicked)
        top.addWidget(self.go)
        root.addLayout(top)

        banner_box = W.QFrame()
        banner_box.setObjectName("ecBanner")
        bl = W.QHBoxLayout(banner_box)
        bl.setContentsMargins(12, 7, 12, 7)
        self.banner = W.QLabel(
            "A / U2 + B / U1 同时校准 · C 仅监测    |    10 A · 600 rpm    |    10 kHz RTT")
        self.banner.setWordWrap(True)
        bl.addWidget(self.banner)
        root.addWidget(banner_box)
        self.note = W.QLabel("连接 J-Link 并退出其他调试工具。校准前只检测，不会转动。")
        self.note.setWordWrap(True)
        self.note.setStyleSheet(f"color:{MUTED}")
        root.addWidget(self.note)

        cards_row = W.QHBoxLayout()
        cards_row.setSpacing(6)
        self.cards = []
        for name, color in zip(("A / U2", "B / U1", "C / 4Z"), LANE_COLORS):
            card = W.QFrame()
            card.setObjectName("panel")
            lay = W.QHBoxLayout(card)
            lay.setContentsMargins(12, 7, 12, 7)
            lab = W.QLabel(name + "    待检测")
            lab.setStyleSheet(f"color:{color};font-weight:600")
            lay.addWidget(lab)
            self.cards.append(lab)
            cards_row.addWidget(card, 1)
        root.addLayout(cards_row)

        self.settings = W.QFrame()
        self.settings.setObjectName("panel")
        sl = W.QHBoxLayout(self.settings)
        sl.setContentsMargins(10, 7, 10, 7)
        self.profile_fields = []
        for i, (axis, gain) in enumerate(DEFAULT_PROFILE):
            group = W.QHBoxLayout()
            name = W.QLabel(("A / U2", "B / U1")[i])
            name.setStyleSheet(f"color:{LANE_COLORS[i]};font-weight:600")
            group.addWidget(name)
            group.addSpacing(10)
            group.addWidget(W.QLabel("增益轴"))
            ax = W.QComboBox()
            ax.addItems(["X", "Y"])
            ax.setCurrentIndex(axis - 1)
            ax.setFixedWidth(64)
            group.addWidget(ax)
            group.addWidget(W.QLabel("增益"))
            val = W.QComboBox()
            val.addItems([f"0x{v:02X}" for v in range(256)])
            val.setCurrentIndex(gain)
            val.setFixedWidth(92)
            group.addWidget(val)
            self.profile_fields.append((ax, val))
            sl.addLayout(group, 1)
            if i == 0:
                sep = W.QFrame()
                sep.setFrameShape(W.QFrame.VLine)
                sep.setStyleSheet("color:#2b313a")
                sl.addWidget(sep)
        root.addWidget(self.settings)

        self.live_label = W.QLabel("实时角度：—    电机温度：—    驱动板温度：—")
        self.live_label.setStyleSheet(f"color:{MUTED};font-size:9pt")
        root.addWidget(self.live_label)

        self.chart_panel = W.QFrame()
        self.chart_panel.setObjectName("panel")
        cl = W.QVBoxLayout(self.chart_panel)
        cl.setContentsMargins(7, 5, 7, 5)
        self.figure = Figure(figsize=(12, 5.4), dpi=100, facecolor=BG)
        self.canvas = FigureCanvas(self.figure)
        self.canvas.setMinimumHeight(330)
        self.canvas.setStyleSheet(f"background:{BG}")
        cl.addWidget(self.canvas)
        root.addWidget(self.chart_panel, 1)
        self.live_wave = LiveWave()
        root.addWidget(self.live_wave)
        self._make_graphs()

    def _make_graphs(self):
        self.figure.clear()
        self.figure.subplots_adjust(left=.067, right=.978, top=.925, bottom=.115,
                                     hspace=.85, wspace=.22)
        axes = self.figure.subplots(3, 2, squeeze=False, height_ratios=[1.15, 1, 1])
        self.graphs = {}
        self.marked = set()
        for col, lane in enumerate((0, 1)):
            ax, mid, trend = axes[:, col]
            color = LANE_COLORS[lane]
            for a in (ax, mid, trend):
                a.set_facecolor(BG)
                a.grid(color=GRID, linewidth=.6)
                a.tick_params(labelsize=8, colors="#9fb1c5")
                for sp in a.spines.values():
                    sp.set_visible(False)
                a.xaxis.label.set_color("#aebccd")
                a.yaxis.label.set_color("#aebccd")
            ax.set(xlim=(0, 360), ylim=(-20, 20),
                   xticks=range(0, 361, 45), ylabel="相对误差 (°)")
            ax.set_title(f"{'AB'[lane]} / U{2 - lane}    等待匀速段",
                         loc="left", color=color, fontsize=10)
            base, = ax.plot([], [], color="#6e8498", lw=1.4, label="校准前")
            line, = ax.plot([], [], color=color, lw=1.65, label="最新一圈")
            leg = ax.legend(loc="upper right", ncol=2, frameon=False,
                            fontsize=8, borderaxespad=.1)
            for t in leg.get_texts():
                t.set_color("#c7d4e2")
            spectrum = Spectrum(mid, lane, compact=True)
            spectrum.ax.set_title(f"{'AB'[lane]} 频谱 (Hz)", loc="left",
                                  fontsize=9, color=color)
            leg = mid.get_legend()
            if leg:
                for t in leg.get_texts():
                    t.set_color("#c7d4e2")
            trend.set(xlim=(0, 20), ylim=(0, 20),
                      xlabel="匀速段时间 (s)", ylabel="峰值 (°)")
            trend.set_title(f"{'AB'[lane]} 每圈最大绝对误差 · 含跟转偏差",
                            loc="left", fontsize=9, color=color)
            peaks, = trend.plot([], [], lw=1.3, color=color, marker=".", ms=2)
            self.graphs[lane] = (ax, trend, base, line, spectrum, peaks)
        self.canvas.draw_idle()

    def _reset_plots(self):
        self.plots = {0: Turns(0), 1: Turns(1)}
        self._make_graphs()

    def _redraw(self):
        for lane, plot in self.plots.items():
            h = plot.history
            if not h:
                continue
            ax, trend, base, line, spectrum, peaks = self.graphs[lane]
            tick, stage, peak, span, y = h[-1]
            x = [j + .5 for j in range(360)]
            if plot.base:
                base.set_data(x, plot.base[-1])
            line.set_data(x, y)
            spectrum.update(plot.dense[-1], plot.base_spectrum)
            ax.set_title(
                f"{'AB'[lane]} / U{2 - lane}   {stage} · 第 {len(h)} 圈   "
                f"峰值 {peak:.2f}°   峰峰 {span:.2f}°",
                loc="left", color=LANE_COLORS[lane], fontsize=9)
            m = max(5, 5 * (int(max(v[2] for v in h) / 5) + 1))
            ax.set_ylim(-m, 1.35 * m)
            sec = [(v[0] - h[0][0]) / 1e6 for v in h]
            if lane not in self.marked and stage != "基线":
                item = next((it for it in h if it[1] == "校准"), None)
                if item is not None:
                    trend.axvline((item[0] - h[0][0]) / 1e6, ls="--",
                                  color="#d18a57", lw=1.0)
                    self.marked.add(lane)
            peaks.set_data(sec, [v[2] for v in h])
            trend.set_xlim(0, max(20, sec[-1] + 1))
            trend.set_ylim(0, m)
        self.canvas.draw_idle()

    # ---------- controls ----------
    def profile(self):
        return tuple((a.currentIndex() + 1, g.currentIndex())
                     for a, g in self.profile_fields)

    def lock_profile(self, lock):
        for pair in self.profile_fields:
            for f in pair:
                f.setEnabled(not lock)

    def set_external_busy(self, busy):
        self.external_busy = busy
        self._refresh_buttons()

    def _refresh_buttons(self):
        locked = self.busy or self.external_busy
        self.stop_btn.setEnabled(self.busy and not self.stop.is_set())
        self.restore_btn.setEnabled(not locked)
        self.go.setEnabled(not locked and not self.stop.is_set())
        for pair in self.profile_fields:
            for f in pair:
                f.setEnabled(not locked)

    def _set_banner(self, text, warn=False):
        self.banner.setText(text)
        # palette follows the dark main application
        if warn:
            self.banner.setStyleSheet("color:#ffb6aa;background:#2a1b1d;border-radius:5px;padding:2px;")
            parent = self.banner.parentWidget()
            parent.setStyleSheet("QFrame#ecBanner {background:#2b1c1e;border:1px solid #834247;border-radius:7px;}")
        else:
            self.banner.setStyleSheet("")
            parent = self.banner.parentWidget()
            parent.setStyleSheet("")

    def go_clicked(self):
        if self.external_busy:
            return
        if self.busy:
            gate = self.gate
            if not gate or gate.valid != 3 or gate.request or self.stop.is_set():
                return
            if W.QMessageBox.question(
                    self, "开始校准 A/B",
                    "目标 A / U2 与 B / U1 同时校准，C 仅监测。\n\n"
                    + profile_text(gate.params) +
                    "\n10 A、600 rpm，最长约 232 秒，输出约 74 圈。\n"
                    "两颗编码器均可能自动写入 MTP；恢复 MCU 程序无法撤销。\n\n"
                    "确认电机固定、A/B 轴系脱开并可连续转动、人员隔离、供电散热和"
                    "独立过流/过温保护有效、有人值班可随时断电。",
                    W.QMessageBox.Yes | W.QMessageBox.No, W.QMessageBox.No) != W.QMessageBox.Yes:
                return
            if self.busy and gate is self.gate and not self.stop.is_set():
                if gate.valid == 3:
                    gate.request = 3
                    self.go.setText("校准中")
                    self.go.setEnabled(False)
            return
        if W.QMessageBox.question(
                self, "连接检测",
                "连接 J-Link（只连一只），退出其他调试工具，目标已失能。\n"
                "程序会先备份并临时换刷 AB 校准工装，检测通过后再确认是否转动。\n\n"
                "仅支持 128 KiB GD32C103CB、10 对极的受控台架。\n"
                "确认可暂停、复位和刷写，且不接 CANable 也能工作。",
                W.QMessageBox.Yes | W.QMessageBox.No, W.QMessageBox.Yes) != W.QMessageBox.Yes:
            return
        self.start()

    def restore(self):
        if self.busy or self.external_busy:
            return
        pending = self.pending
        if pending:
            folder, uid = pending
            text = f"板号 {uid[:8]} 有未完成的恢复任务。\n备份：{folder.name}\n将按备份恢复整片 128 KiB 主 Flash。"
        else:
            pick, _ = W.QFileDialog.getOpenFileName(
                self, "选择原板备份清单", str(HERE / "records"), "backup.json (backup.json)")
            if not pick:
                return
            folder = Path(pick).parent
            text = f"将按所选原板 backup.json 恢复整片 128 KiB 主 Flash。\n备份：{folder}"
        if W.QMessageBox.question(self, "恢复原始 Flash", text + "\n\n确认目标已失能并保持供电和 J-Link 连接，是否继续？",
                                  W.QMessageBox.Yes | W.QMessageBox.No,
                                  W.QMessageBox.No) != W.QMessageBox.Yes:
            return
        self.start(recovery=folder)

    def request_stop(self):
        if self.busy:
            self.stop.set()
            self.go.setEnabled(False)
            self.stop_btn.setEnabled(False)
            self.banner.setText("已请求停止，等待关桥并恢复原程序...")
            self._set_banner("已请求停止，等待关桥并恢复原程序...", True)

    def open_records(self):
        path = self.path if self.path is not None and self.path.exists() else HERE / "records"
        try:
            path.mkdir(parents=True, exist_ok=True)
            os.startfile(str(path))
        except Exception as exc:
            W.QMessageBox.warning(self, "打开记录", str(exc))

    # ---------- worker lifecycle ----------
    def start(self, recovery=None):
        if self.busy or self.external_busy:
            return
        if self.release_can:
            try:
                self.release_can()
            except Exception:
                pass
        self.path = HERE / "records" / datetime.datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        self.path.mkdir(parents=True, exist_ok=True)
        self.pending = None
        self.restore_btn.setText("恢复原始 Flash")
        self.identity = ""
        self.outcome = ""
        self.ab_result = ""
        self.restored = False
        self.success = False
        self.mtp_result = ""
        self._reset_plots()
        self.live_wave.reset()
        self.live_label.setText("实时角度：—    电机温度：—    驱动板温度：—")
        self._set_banner("准备连接 J-Link    ·    请保持供电和连接")
        self.note.setText("正在核对目标，请勿断开供电或 J-Link。")
        self.channels(["待检测"] * 3)
        self.gate = None if recovery else SharedGate()
        if self.gate:
            self.gate.lane = 2
            self.gate.params = self.profile()
        if self.events is None:
            self.events = mp.Queue()
            self.stop = mp.Event()
        self.busy = True
        self.stop.clear()
        self.lock_profile(True)
        self.stop_btn.setEnabled(True)
        self.go.setText("连接检测")
        self.go.setEnabled(False)
        self.proc = mp.Process(target=calibration_worker,
                               args=(self.path, self.stop, self.gate, self.events, recovery))
        self.proc.start()

    def channels(self, labels):
        for i, b in enumerate(self.cards):
            b.setText(["A / U2", "B / U1", "C / 4Z"][i] + "    " + (labels[i] if i < len(labels) else "—"))

    def _finish(self):
        self.busy = False
        self.gate = None
        self.dismiss_mtp()
        self.stop_btn.setEnabled(False)
        self.stop_btn.setText("请求停止")
        self.go.setText("重新检测")
        self.go.setEnabled(True)
        self.lock_profile(False)
        self._refresh_buttons()
        if self.pending:
            self.restore_btn.setText("恢复原始 Flash（未完成）")
        if self.restored:
            prefix = (self.outcome + "    |    ") if self.outcome else ""
            self._set_banner(prefix + "原程序已恢复并校验    ·    复位暂停")
            if self.mtp_result:
                self.note.setText(self.mtp_result)
            elif self.outcome != "任务中止":
                self.note.setText("已释放 J-Link。按现场规程重新上电，曲线及记录已保留。")
        else:
            self._set_banner("未确认恢复，请查看提示和运行记录", True)
        if (self.ab_result or not self.restored or
                self.outcome in ("任务中止", "A/B 校准未成功")):
            self._set_banner(self.banner.text(), True)
        for plot in self.plots.values():
            folder = self.path / plot.name
            if plot.history:
                try:
                    folder.mkdir(exist_ok=True)
                    plot.save(folder)
                except Exception as exc:
                    self.note.setText("保存记录失败：" + str(exc))
        self.finished.emit()

    def poll(self):
        if self.events is None:
            return
        try:
            update = False
            for _ in range(50):
                try:
                    k, x = self.events.get_nowait()
                except queue.Empty:
                    break
                if k == "ready" and self.gate and not self.gate.request:
                    ok = x == 3 and not self.stop.is_set()
                    self.go.setText("开始校准 A/B")
                    self.go.setEnabled(ok)
                elif k == "phase" and not self.stop.is_set():
                    self._set_banner(x)
                elif k == "live":
                    self._live(x)
                    update = True
                elif k == "ab_result":
                    self.ab_result = x
                elif k == "mtp_prompt":
                    self.mtp_dialog(*x)
                elif k == "mtp_close":
                    self.dismiss_mtp()
                elif k == "mtp_result":
                    self.mtp_result = x
                elif k == "done":
                    self.success = True
                    self.outcome = "A/B 校准成功，后测完成"
                elif k == "failed":
                    self.outcome = self.ab_result or "A/B 校准未成功"
                elif k == "channels":
                    self.channels(x)
                elif k == "note":
                    if x.startswith("目标 "):
                        self.identity = x.split()[1][:8]
                    if x.startswith("正在恢复"):
                        self._set_banner("正在恢复原程序    ·    请勿断电或拔出 J-Link", True)
                        self.go.setEnabled(False)
                        self.stop_btn.setEnabled(False)
                    if x.startswith("128 KiB 已恢复"):
                        self.restored = True
                    if x.startswith("已完成三路"):
                        self.outcome = "三路检测结束"
                    if x.startswith("未启动"):
                        self.outcome = "未启动校准"
                    if x.startswith("A/B 强拖"):
                        self.go.setText("校准中")
                        self.go.setEnabled(False)
                    if not x[:1].isdigit() or "0x72" not in x:
                        self.note.setText(x)
                    if x.startswith("失能监测中") or x.startswith("A/B 强拖"):
                        self.note.setText(
                            f"板号 {self.identity}    ·    A / U2 + B / U1    "
                            f"{profile_text(self.profile())}    滤波 0x88    |    10 A    600 rpm    |    最近 1 秒通信统计")
                elif k == "pending":
                    self.pending = x
                elif k == "error":
                    self.outcome = "已停止" if x == "已请求停止" else "任务中止"
                    self.note.setText(x)
                    if x != "已请求停止":
                        W.QMessageBox.warning(self, "工装提示", x)
                elif k == "end":
                    self._finish()
            if update:
                self._redraw()
            if self.busy and self.proc is not None and self.proc.exitcode not in (None, 0) and self.events.empty():
                self.busy = False
                self.gate = None
                self.dismiss_mtp()
                self._set_banner("采集进程意外退出，请检查现场和原程序恢复状态", True)
                self.stop_btn.setEnabled(False)
                self.go.setText("重新检测")
                self.go.setEnabled(True)
                self.lock_profile(False)
                self._refresh_buttons()
                self.finished.emit()
            if self.mtp_window is not None:
                left = self.mtp_deadline - time.monotonic()
                if left <= 0 or self.stop.is_set():
                    self._mtp_decide(0)
                else:
                    self.mtp_countdown.setText(f"不写入（{int(left) + 1}s）")
        except Exception as exc:
            self.stop.set()
            self.note.setText("绘图失败 · " + str(exc))

    def _live(self, payload):
        ts, motor, driver, part = payload
        try:
            self.live_wave.update_data(ts, motor, driver, part)
        except Exception:
            pass
        try:
            m = np.frombuffer(part, dtype="<u2").reshape(-1, 10)
            if len(m):
                last = m[-1]
                angles = []
                for i in range(3):
                    if last[8] & (1 << i):
                        angles.append(f"{'ABC'[i]} {last[5 + i] * 360 / 65536:.1f}°")
                    else:
                        angles.append(f"{'ABC'[i]} —")
                mt, dt = ntc(motor, 3950), ntc(driver, 3900)
                self.live_label.setText(
                    "实时角度：" + "   ".join(angles) +
                    f"    电机温度：{'—' if mt is None else f'{mt:.1f}℃'}"
                    f"    驱动板温度：{'—' if dt is None else f'{dt:.1f}℃'}")
        except Exception:
            pass
        for plot in self.plots.values():
            plot.feed(part)

    # ---------- MTP optional write dialog ----------
    def mtp_dialog(self, uid, status, deadline, options=3):
        gate = self.gate
        if not gate or gate.decision or self.stop.is_set() or time.monotonic() >= deadline:
            return
        self.mtp_deadline = deadline
        dlg = self.mtp_window = W.QDialog(self)
        dlg.setWindowTitle("A/B 校准未达标")
        dlg.setModal(False)
        dlg.setMinimumWidth(520)
        lay = W.QVBoxLayout(dlg)
        title = W.QLabel("是否将本次补偿写入 MTP？")
        title.setStyleSheet("font-size:14pt;font-weight:600")
        lay.addWidget(title)
        desc = "    ".join(f"{'AB'[i]} / U{2 - i}  0x72 = 0x{status[i]:02X}" for i in (0, 1))
        body = W.QLabel(
            f"板号 {uid[:8]}    ·    {desc}    ·    已关桥\n\n"
            "本次校准未达标。写入将保存当前补偿和寄存器配置，可能覆盖原值。\n"
            "恢复驱动器程序无法撤销。写入期间请保持供电和 J-Link 连接。")
        body.setWordWrap(True)
        lay.addWidget(body)
        buttons = W.QHBoxLayout()
        buttons.addStretch()
        self.mtp_countdown = W.QLabel("")
        self.mtp_countdown.setStyleSheet("color:#f0bc87")
        buttons.addWidget(self.mtp_countdown)
        skip = W.QPushButton("不写入（65s）")
        skip.clicked.connect(lambda: self._mtp_decide(0))
        buttons.addWidget(skip)
        self.mtp_countdown = W.QLabel("")
        for mask in (3, 2, 1):
            if (mask & options) != mask:
                continue
            label = {1: "A", 2: "B", 3: "A+B"}[mask]
            btn = W.QPushButton(f"写入 {label} MTP")
            btn.setStyleSheet("background:#713c25;border-color:#9e5b38;color:#ffd7c2")
            btn.clicked.connect(lambda _=False, n=mask: self._mtp_decide(n))
            buttons.addWidget(btn)
        lay.addLayout(buttons)
        dlg.rejected.connect(lambda: self._mtp_decide(0))
        self.mtp_deadline = deadline
        self.mtp_countdown = skip
        self._mtp_skip = skip
        dlg.show()

    def _mtp_decide(self, mask):
        gate = self.gate
        if self.mtp_window is not None and gate and not gate.decision:
            gate.decision = int(mask) if mask and not self.stop.is_set() and time.monotonic() < self.mtp_deadline else -1
        self.dismiss_mtp()

    def dismiss_mtp(self):
        dlg = self.mtp_window
        if dlg is not None:
            self.mtp_window = None
            dlg.close()
            dlg.deleteLater()

    def shutdown(self):
        """Called by Window.closeEvent: ask the worker to stop, then wait for end."""
        if self.busy:
            self.request_stop()
            return False
        return True
