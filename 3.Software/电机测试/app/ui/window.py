import sys
from threading import Thread
from queue import SimpleQueue
from app.can_driver import Bus
from time import perf_counter

import ctypes
from PySide6 import QtWidgets as W
from PySide6.QtCore import Qt, QTimer, QEvent
from pathlib import Path
from PySide6.QtGui import QShortcut, QIcon
from app.communication.link import Link
from app.communication.drive_status import ENABLE, DISABLE, ZERO, CALIBRATE, IDENTIFY, CLEAR, NAMES, fault_labels
from app.ui.navigation import PanelBar, FloatingPanel
from app.ui.parameters import ParameterPanel
from app.ui.upgrade import UpgradePanel
from app.ui.scope import Scope, Timeline, render_linked


class FaultList(W.QListWidget):
    """One row per asserted PDO fault bit. The raw mask stays above the list."""
    def __init__(self):
        super().__init__()
        self.items = ()
        self.setAccessibleName("错误明细")
        self.setObjectName("faultList")
        self.setSelectionMode(W.QAbstractItemView.NoSelection)
        self.setFocusPolicy(Qt.NoFocus)
        self.setUniformItemSizes(True)
        self.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.setVerticalScrollMode(W.QAbstractItemView.ScrollPerPixel)
        self.setMinimumHeight(22)
        self.hide()

    def update_errors(self, messages):
        if tuple(messages) == self.items:
            return
        self.items = tuple(messages)
        self.clear()
        if messages:
            for text in messages:
                item = W.QListWidgetItem(text, self)
                item.setTextAlignment(Qt.AlignRight | Qt.AlignVCenter)
            self.setMaximumHeight(self.sizeHintForRow(0) * len(messages))
        self.setVisible(bool(messages))


STYLE = """
QWidget {background:#090a0c;color:#e3e6eb;font:10pt "Microsoft YaHei UI";}
QLabel#section {font: bold 12pt Consolas;color:#f4f6fa;}
QFrame#panel {background:#121418;border:1px solid #272b32;border-radius:7px;}
QLabel {background:transparent;}
QDoubleSpinBox,QPushButton,QComboBox {background:#1d2026;border:1px solid #30353d;border-radius:5px;
    padding:5px 7px;min-height:22px;}
QPushButton:hover {background:#2a3039;}
QPushButton:pressed,QPushButton:checked {background:#38404b;}
QFrame#panelBar {background:#11161e;border:1px solid #263240;border-radius:7px;}
QTabBar {background:transparent;}
QTabBar::tab {color:#9dafc3;background:transparent;padding:0 13px;height:28px;
    border:1px solid transparent;border-radius:5px;margin-right:4px;}
QTabBar::tab:hover {color:#ecf1f7;background:#1b2531;}
QTabBar::tab:selected {color:#a1e6e1;background:#1b3037;border-color:#30525a;}
QFrame#panelBar QComboBox {padding:2px 12px;min-height:20px;font-size:12px;}
QLabel#drive {color:#abb8ca;font-size:12px;}
QLabel#notice {color:#ffafa7;background:#241619;border:1px solid #834247;border-radius:5px;padding:4px 9px;}
QListWidget#faultList {background:#121418;color:#ffafa7;border:0;outline:0;}
QListWidget#faultList::item {padding:3px 0;border:0;background:#121418;}
QListWidget#faultList::item:hover {background:#121418;}
QListWidget#faultList QScrollBar:vertical {background:#121418;width:7px;}
QListWidget#faultList QScrollBar::handle:vertical {background:#394858;min-height:14px;border-radius:3px;}
QListWidget#faultList QScrollBar::add-line:vertical, QListWidget#faultList QScrollBar::sub-line:vertical {height:0;}
QListWidget#faultList QScrollBar::add-page:vertical, QListWidget#faultList QScrollBar::sub-page:vertical {background:none;}
QPushButton:disabled {
    color:#727b88;background:#191c20;border-color:#2a2e35;}
QSlider {background:transparent;}
QSlider::groove:horizontal {height:4px;border-radius:2px;background:#373c46;}
QSlider::handle:horizontal {width:12px;margin:-5px 0;border-radius:6px;background:#c9d3e1;}
QSlider::handle:horizontal:hover {background:#5edebc;}
QDoubleSpinBox:focus {border-color:#5edebc;}
QDoubleSpinBox {font:11pt Consolas;}
QToolTip {background:#20232a;color:white;border:1px solid #434955;padding:4px;}
"""


def label(text, kind=""):
    w = W.QLabel(text)
    w.setObjectName(kind)
    return w


def button(text, fn, kind=""):
    w = W.QPushButton(text)
    w.setObjectName(kind)
    w.clicked.connect(fn)
    return w


def row(parent, *items):
    layout = W.QHBoxLayout()
    parent.addLayout(layout)
    for w in items:
        if w is None:
            layout.addStretch()
        else:
            layout.addWidget(w)
    return layout


def panel(layout):
    box = W.QFrame()
    box.setObjectName("panel")
    layout.addWidget(box)
    return W.QVBoxLayout(box)


def probe_usb(result):
    # Local PnP enumeration only. Never open CAN or send a frame here.
    try:
        serials = [device["serial_number"] for device in Bus.detect()]
    except Exception:
        serials = []
    result.put(serials)


class Window(W.QWidget):
    def __init__(self, auto=True):
        super().__init__()
        self.setWindowTitle("电机测试")
        self.setWindowIcon(QIcon(str(Path(__file__).resolve().parents[1] / "assets" / "motor.ico")))
        self.resize(1090, 690)
        self.setMinimumSize(500, 340)
        self.setStyleSheet(STYLE)
        self.task_window = None
        self.trace_mode = 0
        self.session_requests = None
        self.link_factory = Link
        self.worker = None
        self.serial = None
        self.last_connection = None
        self.retry_delay = .2
        self.retry_usb = False
        self.manual_stop = False
        self.auto_connect = auto
        self.resume_can_after_jlink = False
        self.probe = None
        self.next_probe = 0
        self.can_errors = 0
        self.initial_fault = None
        self.can_detail = ""
        self.online = self.busy = self.quitting = False
        self.last = 0
        self.values_rx = None
        self.detail = ""
        self.link_error = ""
        root = W.QVBoxLayout(self)
        root.setContentsMargins(8,8,10,8)
        root.setSpacing(8)
        self.bar = PanelBar()
        root.addWidget(self.bar)
        self.drive_text = self.bar.status
        self.choice = self.bar.choice
        self.switching = False
        self.choice.activated.connect(self.select_node)
        self.pages = W.QStackedWidget()
        root.addWidget(self.pages, 1)
        self.control = W.QWidget()
        self.pages.addWidget(self.control)
        self.parameters = ParameterPanel(self.parameter_link)
        self.pages.addWidget(self.parameters)
        self.probe_pages = W.QStackedWidget()
        self.pages.addWidget(self.probe_pages)
        self.waves = []
        body = W.QHBoxLayout(self.control)
        body.setContentsMargins(0, 0, 0, 0)
        body.setSpacing(10)
        left = W.QVBoxLayout()
        left.setSpacing(8)
        body.addLayout(left, 1)
        self.timeline = Timeline()
        self.plots = []
        for i, name in enumerate(("位置", "速度", "扭矩")):
            scope = Scope(self.timeline, name, i, self.control)
            left.addWidget(scope, 1)
            self.plots.append(scope)
        self.sidebar = W.QWidget()
        right = W.QVBoxLayout(self.sidebar)
        right.setContentsMargins(0, 0, 0, 0)
        self.side_scroll = W.QScrollArea()
        self.side_scroll.setFrameShape(W.QFrame.NoFrame)
        self.side_scroll.setWidgetResizable(True)
        self.side_scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.side_scroll.setStyleSheet("QScrollBar:vertical{width:7px;background:#121418;} QScrollBar::handle:vertical{background:#394858;min-height:20px;}")
        self.side_scroll.setWidget(self.sidebar)
        self.side_scroll.setFixedWidth(324)
        body.addWidget(self.side_scroll)
        self.control.installEventFilter(self)
        self.iap = UpgradePanel(lambda: None if self.parameters.pending or self.parameters.scanning
                                else self.parameter_link())
        self.pages.insertWidget(2, self.iap)
        self.flash = None
        self.flash_page = W.QStackedWidget()
        self.pages.insertWidget(3, self.flash_page)
        # The encoder-calibration page is loaded on first tab activation: its
        # NumPy/Matplotlib/J-Link stack is not needed for CAN-only startup.
        self.encoder_calib = None
        self.motor_test = W.QStackedWidget()
        empty = W.QLabel("编码器校准 · 点击页签加载")
        empty.setStyleSheet("color:#95a7bc")
        empty.setAlignment(Qt.AlignCenter)
        self.motor_test.addWidget(empty)
        self.pages.addWidget(self.motor_test)
        self.panels = (self.control, self.parameters, self.iap, self.flash_page, self.probe_pages, self.motor_test)
        self.floating = {}
        self.bar.tabs.currentChanged.connect(self.show_panel)
        self.bar.tabs.detach_requested.connect(self.detach_panel)
        self._build_controls(right)
        self.notice = label("", "notice")
        self.notice.setTextFormat(Qt.PlainText)
        self.notice.setWordWrap(True)
        self.notice.hide()
        root.addWidget(self.notice)
        self._display = None
        self._exposed = False
        self.timer = QTimer(self, timeout=self.paint_data)
        self.timer.setTimerType(Qt.PreciseTimer)
        self.timer.start(20)
        dark = ctypes.c_int(1)
        ctypes.windll.dwmapi.DwmSetWindowAttribute(ctypes.c_void_p(int(self.winId())), 20,
                                                   ctypes.byref(dark), ctypes.sizeof(dark))
        self.refresh()
        if auto:
            QTimer.singleShot(0, lambda: None if self.manual_stop or self.worker or self.quitting else self.toggle())

    def _build_controls(self, right):
        right.setSpacing(10)
        controls = panel(right)
        controls.setContentsMargins(15, 12, 15, 12)
        controls.setSpacing(7)
        controls.parentWidget().setSizePolicy(W.QSizePolicy.Preferred, W.QSizePolicy.Fixed)
        self.rate = None
        QShortcut("F5", self, activated=lambda: self.toggle() if not self.worker else None)
        QShortcut("Ctrl+D", self, activated=self.disconnect_can)
        self.fields, self.sliders = [], []
        for i, (name, limit) in enumerate(zip(("位置", "速度", "力矩", "Kp", "Kd"),
                                               (100, 100, 100, 100, 10))):
            digits = 3 if i < 3 else 2
            scale = 10**digits
            minimum = -limit if i < 3 else 0
            field = W.QDoubleSpinBox()
            field.setDecimals(digits)
            field.setRange(minimum, limit)
            field.setButtonSymbols(W.QAbstractSpinBox.NoButtons)
            field.setKeyboardTracking(False)
            field.setSingleStep((.01, .1, .1, 1, .1)[i])
            field.setAlignment(Qt.AlignRight)
            field.setFixedWidth(96)
            slider = W.QSlider(Qt.Horizontal)
            slider.setRange(minimum*scale, limit*scale)
            slider.setSingleStep(round(field.singleStep()*scale))
            slider.setPageStep(5*slider.singleStep())
            slider.setToolTip(f"{minimum} … {limit}")
            slider.valueChanged.connect(lambda v, f=field, s=scale: f.setValue(v/s))
            field.valueChanged.connect(lambda v, n=i: self.changed(n))
            title = label(name)
            title.setFixedWidth(42)
            title.setToolTip(("rad","rad/s","N·m","Kp","Kd")[i])
            row(controls, title, slider, field)
            self.fields.append(field)
            self.sliders.append(slider)
        self.enable = button("使能", self.arm, "enable")
        self.disable = button("失能", self.disarm, "stop")
        self.actions = {ENABLE:self.enable, DISABLE:self.disable}
        grid = W.QGridLayout()
        grid.setSpacing(7)
        for code in (CALIBRATE, IDENTIFY, ZERO, CLEAR):
            self.actions[code] = button(NAMES[code], lambda checked=False, c=code: self.request(c))
        for i, widget in enumerate(self.actions.values()):
            grid.addWidget(widget,i//2,i%2)
        grid.setColumnStretch(0,1)
        grid.setColumnStretch(1,1)
        controls.addLayout(grid)
        self.control_layout, self.button_grid = controls, grid
        QShortcut("Esc", self, activated=self.disarm)
        temps = panel(right)
        temps.setContentsMargins(15, 11, 15, 11)
        temps.setSpacing(5)
        self.temp_layout = temps
        self.temps = [label("—", "section"), label("—", "section")]
        for txt, value in zip(("电机温度", "驱动器温度"), self.temps):
            row(temps, label(txt), None, value)
        self.fault_title = label("错误码")
        self.fault_code = label("—", "section")
        self.fault_code.setStyleSheet("color:#ffffff;")
        row(temps, self.fault_title, None, self.fault_code)
        self.faults = FaultList()
        temps.addWidget(self.faults)
        self._fault_state = None
        self._temperature_state = (None, None)
        self._status_state = None
        right.addStretch()

    def _load_optional(self, panel):
        # An unprogrammed unit has no CAN endpoint. Only stop idle discovery.
        if (panel is self.flash_page and not self.online and not self.busy
                and not self.iap.active and not self.quitting and not self.last_connection):
            self.disconnect_can()
        if panel is self.motor_test and self.encoder_calib is None:
            try:
                from app.ui.encoder_calibration import EncoderCalibrationPage
                self.encoder_calib = EncoderCalibrationPage(self.suspend_can_for_jlink)
                self.encoder_calib.finished.connect(self.jlink_finished)
                panel.addWidget(self.encoder_calib)
                panel.setCurrentWidget(self.encoder_calib)
            except (ImportError, OSError) as exc:
                note = W.QLabel(f"编码器校准无法加载，CAN 功能仍可使用。\\n{exc}")
                note.setAlignment(Qt.AlignCenter)
                note.setTextFormat(Qt.PlainText)
                panel.addWidget(note)
                panel.setCurrentWidget(note)
            return
        if panel not in (self.flash_page, self.probe_pages) or panel.count():
            return
        try:
            if panel is self.flash_page:
                from app.ui.flash import FlashPanel
                # J-Link flashing only needs the J-Link probe. A failed CAN
                # probe/reconnect must not disable first-time programming on
                # blank boards. Refuse only when CAN is online or controlling.
                self.flash = FlashPanel(self.flash_available)
                self.flash.can_off.clicked.connect(self.disconnect_can)
                self.flash.running.connect(self.bar.tabs.setDisabled)
                self.flash.running.connect(self.flash_running)
                panel.addWidget(self.flash)
            else:
                from app.ui.wave_page import WavePage, PROBE_MODES
                self.waves = [WavePage(name) for name in PROBE_MODES]
                for page in self.waves:
                    page.switch.connect(panel.setCurrentIndex)
                    panel.addWidget(page)
        except (ImportError, OSError) as exc:
            note = W.QLabel(f"此功能无法加载，CAN 通信仍可使用。\n{exc}")
            note.setAlignment(Qt.AlignCenter)
            note.setTextFormat(Qt.PlainText)
            panel.addWidget(note)

    def flash_available(self):
        """J-Link batch flashing is independent of CANable presence/discovery."""
        return not (self.online or self.iap.active or self.busy or self.quitting
                    or getattr(self, "encoder_calib", None) is not None
                    and self.encoder_calib.busy)

    def flash_running(self, running):
        # Stop an offline CAN discovery/retry loop while SWD flashes the MCU.
        # If CAN is online, flash_available() has already refused the start.
        if running:
            # A finished J-Link operation must bring CAN back automatically in
            # the normal auto-connect app. --flash/--offline stay offline-by-entry.
            self.resume_can_after_jlink = bool(self.auto_connect)
            if not self.online and (self.worker or self.retry_usb):
                self.disconnect_can()
        cal = getattr(self, "encoder_calib", None)
        if cal is not None:
            cal.set_external_busy(bool(running))
        if not running:
            self.jlink_finished()

    def suspend_can_for_jlink(self):
        """Pause CAN while an SWD/J-Link task flashes the target firmware."""
        if self.quitting:
            return
        self.resume_can_after_jlink = bool(self.auto_connect)
        if self.worker or self.retry_usb or self.online:
            self.disconnect_can()

    def jlink_finished(self):
        """Resume normal CAN discovery after J-Link calibration/flashing."""
        if self.quitting or not self.resume_can_after_jlink:
            return
        self.resume_can_after_jlink = False
        self.manual_stop = False
        self.retry_usb = True
        self.next_probe = perf_counter()
        self.retry_delay = .2
        self.refresh()

    def detach_panel(self, index, point):
        tabs = self.bar.tabs
        if (self.quitting or index in self.floating or len(self.floating) >= len(self.panels)-1
                or not 0 <= index < len(self.panels)):
            return
        page = self.panels[index]
        self._load_optional(page)
        if self.focusWidget() in self.fields:
            field = self.focusWidget()
            field.setValue(field.value())
        self.pages.removeWidget(page)
        shell = FloatingPanel(self, tabs.tabText(index), page, point)
        self.floating[index] = shell
        shell.returned.connect(lambda: self.restore_panel(index))
        QShortcut("Esc", shell, activated=self.disarm)
        QShortcut("Ctrl+D", shell, activated=self.disconnect_can)
        fallback = next(i for i in (0, 4, 1, 2, 5, 3) if i not in self.floating)
        tabs.setCurrentIndex(fallback)
        tabs.setTabVisible(index, False)
        shell.show()
        shell.raise_()
        shell.activateWindow()
        self.timeline.dirty = True

    def restore_panel(self, index):
        shell = self.floating.pop(index, None)
        if shell is None:
            return
        page = self.panels[index]
        shell.layout().removeWidget(page)
        at = sum(i not in self.floating for i in range(index))
        self.pages.insertWidget(at, page)
        self.bar.tabs.setTabVisible(index, True)
        self.bar.tabs.setCurrentIndex(index)
        self.timeline.dirty = True
        if not self.quitting:
            self.raise_()
            self.activateWindow()

    def show_panel(self, index):
        if index < 0 or index in self.floating:
            return
        page = self.panels[index]
        field = self.focusWidget()
        if page is not self.control and field in self.fields:
            # Prevent Qt's focus-out commit from publishing an unfinished target.
            field.setValue(field.value())
        if page is not self.parameters and 1 not in self.floating:
            self.parameters.cancel_scan()
        self._load_optional(page)
        self.pages.setCurrentWidget(page)
        if page is self.control and self._exposed:
            render_linked(self.plots)

    def parameter_link(self):
        link = self.worker
        if self.online and link and not self.switching and not self.iap.active and not self.busy and not self.quitting and not link.closing.is_set():
            return link
        return None

    def values(self):
        return tuple(f.value() for f in self.fields)

    def changed(self, index):
        field, slider = self.fields[index], self.sliders[index]
        slider.setValue(round(field.value() * 10**field.decimals()))
        self.publish()

    def publish(self):
        if self.worker and not self.switching and not self.worker.closing.is_set() and not self.retry_usb:
            self.worker.publish(self.values())

    def refresh(self):
        self.choice.setEnabled(not (self.switching or self.busy or self.iap.active or
                                    self.parameters.pending or self.parameters.scanning))
        if not self.online and self.iap.node is not None:
            self.iap.bind(None)
        if not self.online and self.parameters.node is not None:
            self.parameters.bind(None)
        # All readouts use one observation time, including ticks without new data.
        received = bool(self.online and self.last)
        age = perf_counter()-self.last if received else float("inf")
        fresh = age < .2
        stale = received and not fresh
        status = (self.online, self.worker is not None, self.retry_usb, self.link_error,
                  self.busy, self.detail, fresh, stale, self.iap.active, self.trace_mode)
        if status != self._status_state:
            self._status_state = status
            self._update_status(fresh, stale)
        mask = int(self.values_rx[-1]) if fresh else -1
        primary = self.initial_fault if self.online and not stale and mask < 0 else None
        if (mask, primary) != self._fault_state:
            self._fault_state = mask, primary
            # Old 16-byte PDOs lack a bitmask. A probe result is a single fault ID.
            self.fault_title.setText("主错误码" if primary is not None else "错误码")
            code = f"0x{mask:08X}" if mask >= 0 else (str(primary) if primary is not None else "—")
            self.fault_code.setText(code)
            self.faults.update_errors(fault_labels(mask, primary))
        temps = (self.values_rx[3], self.values_rx[4]) if age < .25 else (None, None)
        if temps != self._temperature_state:
            for label, value, old in zip(self.temps, temps, self._temperature_state):
                if value != old:
                    label.setText(f"{value:.1f} °C" if value is not None and value > -3276.8 else "—")
            self._temperature_state = temps

    def _update_status(self, fresh, stale):
        if not self.online:
            waiting = '等待 CANable' if self.retry_usb else ('连接中' if self.worker else '未连接')
            msg = '连接异常' if self.link_error else waiting
            color = '#f2b27a' if self.link_error else '#8193a8'
        elif self.iap.active:
            msg, color = 'IAP 升级中', '#92dcd8'
        elif self.trace_mode:
            msg, color = NAMES[self.trace_mode]+"中", "#92dcd8"
        elif self.switching and self.busy:
            msg, color = self.detail, '#92dcd8'
        elif stale:
            msg, color = '反馈中断', '#f2b27a'
        elif self.busy:
            msg, color = self.detail, '#92dcd8'
        elif fresh:
            msg, color = '已连接', '#5edebc'
        else:
            msg, color = '等待 PDO', '#8193a8'
        self.bar.set_status(msg, color)
        notice = self.link_error or ("PDO 反馈中断" if stale and not self.iap.active and not self.trace_mode else "")
        if notice != self.notice.text():
            self.notice.setText(notice)
            self.notice.setVisible(bool(notice))

    def reconnect_usb(self):
        if self.worker or self.quitting or not self.retry_usb or self.manual_stop:
            return
        if self.probe is None:
            if perf_counter() >= self.next_probe:
                self.probe = SimpleQueue()
                Thread(target=probe_usb, args=(self.probe,), daemon=True).start()
            return
        if self.probe.empty():
            return
        serials = self.probe.get()
        self.probe = None
        self.next_probe = perf_counter()+.25
        if self.serial is None and len(serials)==1:
            self.serial = serials[0]
        if self.serial and serials.count(self.serial)==1:
            self.toggle()

    def disconnect_can(self):
        self.manual_stop = True
        self.retry_usb = self.online = False
        self.probe = None
        if self.worker:
            self.worker.closing.set()
        else:
            self.link_error = ""
        self.refresh()

    def toggle(self):
        if getattr(self, "encoder_calib", None) is not None and self.encoder_calib.busy:
            self.link_error = "编码器校准中，请先完成校准并恢复原程序"
            self.refresh()
            return
        if self.flash and self.flash.job:
            self.link_error = "请先停止批量烧录再连接 CAN"
            return
        if self.worker:
            self.disconnect_can()
            return
        else:
            if self.last:
                self.timeline.reset()
            self.last = 0
            self.rate = None
            self.link_error = ""
            self.detail = "连接中"
            self.manual_stop = False
            self.can_errors = 0
            self.initial_fault = None
            self.probe = None
            recovering = self.retry_usb
            if not recovering:
                self.choice.clear()
            if recovering:
                for field in self.fields:
                    field.setValue(0)
            self.retry_usb = False
            options = {"serial":self.serial} if self.serial else {}
            if recovering:
                options["recovery"] = self.last_connection or ()
            self.worker = self.link_factory(self.values(), node=None, **options)
            self.worker.start()
        self.refresh()

    def select_node(self, i):
        self.choice.hidePopup()
        node = self.choice.itemData(i)
        if not self.worker or self.worker.closing.is_set():
            return
        if not self.online:
            if node and not self.switching:
                self.choice.hide()
                self.worker.select_node(node)
            return
        current = self.parameters.node
        self.choice.setCurrentIndex(self.choice.findData(current))
        if (not node or node == current or self.parameters.pending or
                self.parameters.scanning or not self.parameter_link()):
            return
        self.switching = True
        self.worker.switch_node(node)
        self.refresh()

    def _select_drive(self, node):
        if self.session_requests:
            self.session_requests.history.reset()
        self.choice.setCurrentIndex(self.choice.findData(node))
        self.choice.setVisible(self.choice.count() > 2)
        self.parameters.bind(node)
        self.iap.bind(node)
        self.switching = False

    def poll(self):
        link = self.worker
        finished = not link.process.is_alive()
        if not finished:
            warning = link.supervise()
            if warning:
                self.online = self.busy = False
                self.retry_usb = not (self.quitting or self.manual_stop)
                self.link_error = "通信超时 · 请确认失能"
                self.setToolTip(warning)
        for kind, data in link.drain_events():
            if self.session_requests:
                self.session_requests.event_result(link, kind, data)
            if kind == "trace_mode":
                self.trace_mode = data
                continue
            if kind == "trace":
                if self.task_window:
                    self.task_window.consume(*data)
                continue
            if kind == "rate":
                self.rate = data
            elif kind == "iap":
                self.iap.progress(data)
            elif kind == "iap_done":
                self.iap.finish(*data)
            elif kind == "adapter":
                self.serial = data
            elif kind == "initial_fault":
                self.initial_fault = data
            elif kind == "can_error":
                self.can_errors, self.can_detail = data
                self.setToolTip(f"CAN 错误帧 {self.can_errors} · 最近 {self.can_detail}")
            elif kind == "usb":
                # Waiting for the first adapter is normal. Keep a real link loss visible.
                if self.online or self.last or self.manual_stop:
                    self.link_error = "CANable 连接中断，请确认失能"
                self.online = self.busy = False
                self.retry_usb = not (self.quitting or self.manual_stop)
                self.next_probe = perf_counter()+.25
                self.setToolTip(data)
            elif kind in ("sdo", "scan", "scan_done"):
                if not self.online or finished or link.closing.is_set():
                    continue
                if kind == "sdo":
                    self.parameters.complete(*data)
                elif kind == "scan":
                    self.parameters.scan_result(*data)
                else:
                    self.parameters.finish_scan(data)
            elif kind == "nodes":
                self.choice.clear()
                self.choice.addItem("选择节点")
                for node in data:
                    self.choice.addItem(f"ID {node}",node)
                self.choice.show()
                self.choice.showPopup()
            elif kind == "restarting":
                self.switching = self.busy = True
                self.detail = f"重启中 · 等待 ID {data}"
                self.last = 0
                self.timeline.reset()
            elif kind == "address_ready":
                if self.online and not link.closing.is_set():
                    old = self.choice.findData(self.parameters.node)
                    if old >= 0:
                        self.choice.setItemText(old, f"ID {data}")
                        self.choice.setItemData(old, data)
                    for field in self.fields:
                        field.setValue(0)
                    link.resume_node(data)
            elif kind == "address_failed":
                self.manual_stop = True
                self.retry_usb = self.online = self.busy = False
                self.link_error = (f"ID {data} 未响应" if data else "改号未确认") + "，请重新连接"
                self.setToolTip(self.link_error)
            elif kind == "switch_failed":
                self.switching = False
                W.QToolTip.showText(self.choice.mapToGlobal(self.choice.rect().bottomLeft()), data, self)
                self.publish()
            elif kind in ("switched", "renumbered"):
                if not self.online or link.closing.is_set():
                    continue
                renamed = kind == "renumbered"
                node, boundary = data
                link.samples.consumed = boundary
                self.timeline.reset()
                self.last = 0
                self.initial_fault = self.rate = self.values_rx = None
                self.last_connection = node, self.last_connection[1]
                self.setToolTip(f"ID {node}")
                for field in self.fields:
                    field.setValue(0)
                self.iap.clear_image()
                self._select_drive(node)
                if renamed:
                    self.busy = False
                    self.parameters.values[0x2040].show_value(str(node))
                    self.parameters.message(f"已回读确认 ID {node}")
                self.publish()
            elif kind == "open":
                self.online = not link.closing.is_set()
                node, (arb, rate, sp, dsp) = data
                if self.online:
                    self.last_connection = data
                    if self.choice.findData(node) < 0:
                        self.choice.clear()
                        self.choice.addItem("选择节点")
                        self.choice.addItem(f"ID {node}", node)
                    self._select_drive(node)
                self.detail = f"ID {node}   {arb/1e6:g}M / {rate/1e6:g}M   {sp:.0%} / {dsp:.0%}"
                self.setToolTip(self.detail)
            else:
                self.detail = data
                if kind == "done":
                    if self.task_window and self.task_window.waiting:
                        self.task_window.acknowledge(data)
                    self.busy = False
                if kind == "status":
                    self.link_error = data
                if (kind == "done" and "请求被拒绝" not in data and "受理" not in data):
                    anchor = self.disable if self.sidebar.isVisible() else self.drive_text
                    W.QToolTip.showText(anchor.mapToGlobal(anchor.rect().bottomLeft()), data, self)
        rows = None if self.switching else link.samples.read()
        if rows is not None:
            self.push(rows)
        if finished:
            # Also cover no matching node, unexpected process exit and failure
            # during discovery. Manual disconnect must always win.
            if not self.manual_stop and not self.quitting:
                self.retry_usb = True
                self.next_probe = perf_counter() + self.retry_delay
                self.retry_delay = min(.5, self.retry_delay * 2)
            self.online = self.busy = False
            self.trace_mode = 0
            if self.task_window and not self.task_window.ended:
                self.task_window.finish("连接已断开，任务结果未知",False)
            link.release()
            self.worker = None
            self.switching = False
            self.choice.hidePopup()
            self.choice.hide()
            if not self.link_error and not self.retry_usb:
                self.setToolTip("")
            if self.quitting:
                self.close()

    def push(self, rows):
        self.retry_delay = .2
        self.last = rows[-1,0]
        self.values_rx = rows[-1,4:].copy()
        if self.values_rx[-1] >= 0:
            self.initial_fault = None
        if self.session_requests:
            self.session_requests.history.append(rows)
        self.timeline.append(rows)

    def arm(self):
        self.request(ENABLE)

    def request(self, code):
        session = self.worker
        if not self.online or (self.switching and code != DISABLE) or not session or session.closing.is_set():
            return
        # 控制字应答不含操作码，一次只等待一条，失能可抢占。
        if code == DISABLE:
            self.parameters.interrupt()
        elif self.busy or self.parameters.pending or self.iap.active:
            return
        self.busy = True
        if self.switching:
            session.cancel_switch_and_stop(self.parameters.node)
        else:
            session.request(code)
        if code in (CALIBRATE, IDENTIFY):
            from .task_window import TaskWindow
            if self.task_window:
                self.task_window.close()
            self.task_window = TaskWindow(self,code)
            self.task_window.show()
        self.detail = "正在请求" + NAMES[code]
        self.refresh()

    def disarm(self):
        self.request(DISABLE)

    def showEvent(self, event):
        super().showEvent(event)
        handle = self.windowHandle()
        if handle is not None and handle is not self._display:
            self._display = handle
            handle.installEventFilter(self)
        self._exposed = False
        self._sync_display()

    def hideEvent(self, event):
        self._exposed = False
        super().hideEvent(event)

    def _fit_controls(self, size):
        small = size.height() < 500 or size.width() < 785
        self.side_scroll.setFixedWidth(max(218,min(278,size.width()//3)) if small else 324)
        if getattr(self, "_compact", None) == small:
            return
        self._compact = small
        pad = 6 if small else 15
        self.control_layout.setContentsMargins(pad, 6 if small else 12, pad, 6 if small else 12)
        self.temp_layout.setContentsMargins(pad, 4 if small else 11, pad, 4 if small else 11)
        self.temp_layout.setSpacing(1 if small else 5)
        self.sidebar.layout().setSpacing(4 if small else 10)
        self.control_layout.setSpacing(3 if small else 7)
        self.button_grid.setSpacing(3 if small else 7)
        for field in self.fields:
            field.setFixedWidth(77 if small else 96)
        self.sidebar.setStyleSheet("""
            QPushButton, QDoubleSpinBox { padding:1px 3px; min-height:20px; font-size:12px; }
            QLabel {font-size:12px;} QLabel#section {font-size:13px;}
        """ if small else "")

    def eventFilter(self, obj, event):
        if event.type() == QEvent.Resize and obj is getattr(self,"control",None):
            self._fit_controls(event.size())
        if event.type() == QEvent.Expose and obj is self._display:
            self._sync_display()
        return super().eventFilter(obj, event)

    def _sync_display(self):
        # Rebuild once from the latest ring snapshot before the first exposed paint.
        # No USB polling or synchronous repaint from inside a native window event.
        visible = bool(self.isVisible() and not self.isMinimized()
                       and self._display and self._display.isExposed())
        if visible and not self._exposed:
            self._exposed = True
            self.timeline.dirty = True
            if self.control.isVisible():
                render_linked(self.plots)
        elif not visible:
            self._exposed = False

    def paint_data(self):
        if self.worker:
            self.poll()
        elif self.retry_usb:
            self.reconnect_usb()
        if self.quitting:
            return
        self.refresh()
        if not self.control.isVisible():
            return
        if self._exposed or 0 in self.floating:
            render_linked(self.plots)
        elif self.isVisible() and not self.isMinimized():
            self._sync_display()

    def closeEvent(self, event):
        if self.flash and self.flash.job:
            event.ignore()
            if self.flash.start.isEnabled():
                self.flash.toggle()
            self.flash.job.finished.connect(self.close, Qt.UniqueConnection)
            return
        cal = getattr(self, "encoder_calib", None)
        if cal is not None and cal.busy:
            event.ignore()
            self.resume_can_after_jlink = False
            cal.finished.connect(self.close, Qt.UniqueConnection)
            if not cal.stop.is_set():
                cal.request_stop()
            return
        self.retry_usb = False
        self.quitting = True
        self.bar.tabs.clear_preview()
        for shell in list(self.floating.values()):
            shell.close()
        for page in self.waves:
            page.timer.stop()
        if self.worker:
            self.worker.closing.set()
            self.setEnabled(False)
            event.ignore()
            return
        self.timer.stop()
        W.QToolTip.hideText()
        event.accept()


def main():
    ctypes.windll.shell32.SetCurrentProcessExplicitAppUserModelID("C3.MotorTest")
    app = W.QApplication(sys.argv)
    app.setApplicationName("电机测试")
    import os
    if "--sim" in sys.argv or "C3_TEST_SESSION" in os.environ:
        raise SystemExit("Unsupported launch mode")
    window = Window(auto="--offline" not in sys.argv and "--flash" not in sys.argv)
    if "--flash" in sys.argv:
        window.bar.tabs.setCurrentIndex(window.panels.index(window.flash_page))
    if "--jlink" in sys.argv:
        window.bar.tabs.setCurrentIndex(window.panels.index(window.probe_pages))
        if window.waves:
            window.waves[0].start_preview()
    if "--flash" not in sys.argv:
        from app.ui.session_bridge import SessionBridge
        window.session_bridge = SessionBridge(window)
    window.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
