"""Independent RTT and HSS panels with a common trace renderer."""
from functools import lru_cache, partial
from pathlib import Path
from time import perf_counter

from PySide6 import QtWidgets as W
from PySide6.QtCore import Qt, QTimer, Signal, QSize, QMimeData, QPoint
from PySide6.QtGui import QColor, QIcon, QPixmap, QDrag, QPainter

from .preview import EXAMPLES, RTT_EXAMPLES, channel_selection, sample_times, synthesize
from .traces import Traces
from .symbol_picker import SymbolPicker

DEFAULT_ELF = Path(__file__).resolve().parents[4]/"2.Firmware"/"c3_app"/"build"/"c3_app.elf"
STYLE = """
QFrame#probeBox {background:#11161e;border:1px solid #263240;border-radius:7px;}
QWidget#transparent, QScrollArea, QScrollArea > QWidget > QWidget {background:transparent;border:0;}
QFrame#probeBox QLabel {background:transparent;}
QFrame#probeBox QPushButton, QFrame#probeBox QComboBox {padding:3px 10px;min-height:22px;}
QFrame#probeBox QPushButton#action, QFrame#probeBox QPushButton:checked {
    background:#19343b;color:#9ce9e2;border-color:#356466;}
QFrame#probeBox QPushButton#action:hover {background:#255159;}
QFrame#probeBox QPushButton#action:disabled {background:#19242b;color:#768893;border-color:#253844;}
QFrame#probeBox QPushButton#sub {color:#aec1d7;background:#19232f;border-color:#2a3948;}
QFrame#probeBox QPushButton#sub:hover {color:#e3efff;background:#233445;}
QFrame#probeBox QComboBox QAbstractItemView {background:#182330;color:#e3edf8;selection-background-color:#2d4858;}
QFrame#probeBox QPushButton#legend {
    text-align:left; padding:3px 6px; min-height:25px; font-size:12px;
    background:transparent; color:#c6d3df; border:0;}
QPushButton#legend QToolButton {background:transparent;border:0;color:#839bae;font-size:16px;}
QPushButton#legend QToolButton:hover {background:#294153;color:white;border-radius:4px;}
QFrame#probeBox QPushButton#legend:hover {background:#19232f;}
QFrame#probeBox QPushButton#legend:checked {color:#ffffff;background:#253b4a;}
QMenu {background:#19232f;color:#e3edf8;border:1px solid #354558;padding:4px;}
QMenu::item {padding:6px 16px;border-radius:3px;}
QMenu::item:selected {background:#294153;}
QLabel#metric {color:#e7eef6;font:13px Consolas;}
QLabel#subtle {color:#92a6bb;font-size:12px;}
QLabel#heading {font:bold 10pt "Microsoft YaHei UI";}
QScrollBar:vertical {background:#11161e;width:7px;}
QScrollBar::handle:vertical {background:#394858;min-height:25px;border-radius:3px;}
QScrollBar::add-line:vertical,QScrollBar::sub-line:vertical {height:0;}
QScrollBar::add-page:vertical,QScrollBar::sub-page:vertical {background:none;}
"""

def label(text="", name="subtle"):
    w = W.QLabel(text)
    w.setTextFormat(Qt.PlainText)
    w.setObjectName(name)
    return w


def button(text, fn, name="", tip=""):
    w = W.QPushButton(text)
    w.setObjectName(name)
    w.setCursor(Qt.PointingHandCursor)
    w.setToolTip(tip)
    w.clicked.connect(lambda: fn())
    return w


def box(parent, horizontal=False):
    frame = W.QFrame()
    frame.setObjectName("probeBox")
    parent.addWidget(frame)
    layout = W.QHBoxLayout(frame) if horizontal else W.QVBoxLayout(frame)
    layout.setContentsMargins(11,9,11,9)
    layout.setSpacing(8)
    return layout


def scroll(widget):
    area = W.QScrollArea()
    area.setWidgetResizable(True)
    area.setFrameShape(W.QFrame.NoFrame)
    area.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
    area.setWidget(widget)
    return area


@lru_cache(maxsize=8)
def scope_icon(name):
    paths = {
        "hidden": '<path d="M2 2l16 16M4.5 6A14 14 0 0 0 1 10q6 8 13 4.5M8 4.5Q14 3 19 10l-2 2.5M7.5 8a3 3 0 0 0 4.5 4.5"/>',
        "visible": '<path d="M1 10Q10-2 19 10Q10 22 1 10Z"/><circle cx="10" cy="10" r="2.7"/>',
    }
    icon = QIcon()
    for mode, color in ((QIcon.Normal, "#718398" if name == "hidden" else "#c0cddc"),
                        (QIcon.Disabled, "#4e6073")):
        pixmap = QPixmap()
        svg = (f'<svg xmlns="http://www.w3.org/2000/svg" width="48" height="48" viewBox="0 0 20 20" '
               f'fill="none" stroke="{color}" stroke-width="1.5" stroke-linecap="round" '
               f'stroke-linejoin="round">{paths[name]}</svg>')
        pixmap.loadFromData(svg.encode(), "SVG")
        icon.addPixmap(pixmap, mode)
    return icon


class WaveField(W.QPushButton):
    """Drag to place, click to highlight. Visibility belongs to the eye button."""
    deselected = Signal(str)

    def __init__(self, chart, name, color):
        super().__init__()
        self.setObjectName("legend")
        self.setToolTip(name)
        self.setAccessibleName(name)
        self.setCursor(Qt.OpenHandCursor)
        self.setSizePolicy(W.QSizePolicy.Ignored, W.QSizePolicy.Fixed)
        self.setFixedHeight(32)
        self.chart, self.name, self.color = chart, name, color
        self.start = None
        self.eye = W.QToolButton(self)
        self.eye.setFixedSize(22, 22)
        self.eye.setIconSize(QSize(16, 16))
        self.eye.setCursor(Qt.PointingHandCursor)
        self.eye.clicked.connect(lambda: self.chart.toggle_field(name))
        self.remove = W.QToolButton(self)
        self.remove.setText("×")
        self.remove.setAccessibleName("取消选择 " + name)
        self.remove.setToolTip("取消选择参数")
        self.remove.setFixedSize(22, 22)
        self.remove.setCursor(Qt.PointingHandCursor)
        self.remove.clicked.connect(lambda: self.deselected.emit(name))
        self.setCheckable(True)
        self.clicked.connect(lambda: self.chart.highlight(name))
        self.setIconSize(QSize(30, 14))

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self.eye.move(self.width()-48, (self.height()-22)//2)
        self.remove.move(self.width()-25, (self.height()-22)//2)
        self.update_text()

    def update_text(self):
        limit = self.width() - 94
        self.setText(self.fontMetrics().elidedText(self.name, Qt.ElideMiddle, max(10, limit)))

    def sync(self, hidden):
        self.eye.setIcon(scope_icon("hidden" if hidden else "visible"))
        self.eye.setToolTip("显示波形" if hidden else "隐藏波形")
        self.eye.setAccessibleName(self.eye.toolTip() + " " + self.name)
        self.setChecked(self.chart.highlighted == self.name)
        self.update_text()
        swatch = QPixmap(30, 14)
        swatch.fill(Qt.transparent)
        p = QPainter(swatch)
        for x in (1, 5):
            for y in (2, 6, 10):
                p.fillRect(x, y, 2, 2, QColor("#526478"))
        p.fillRect(12, 6, 17, 2, QColor("#465568" if hidden else self.color))
        p.end()
        self.setIcon(QIcon(swatch))

    def mime_data(self):
        data = QMimeData()
        data.setData(self.chart.mime_type, self.name.encode("utf-8"))
        return data

    def mousePressEvent(self, event):
        self.start = event.position().toPoint() if event.button() == Qt.LeftButton else None
        super().mousePressEvent(event)

    def mouseMoveEvent(self, event):
        if self.start is None or not event.buttons() & Qt.LeftButton:
            return super().mouseMoveEvent(event)
        if (event.position().toPoint()-self.start).manhattanLength() < W.QApplication.startDragDistance():
            return
        self.start = None
        self.setDown(False)
        drag = QDrag(self)
        drag.setMimeData(self.mime_data())
        drag.setPixmap(self.grab())
        drag.setHotSpot(QPoint(-10, -12))
        drag.exec(Qt.MoveAction)
        drag.deleteLater()

    def mouseReleaseEvent(self, event):
        self.start = None
        super().mouseReleaseEvent(event)


PROBE_MODES = ("RTT", "HSS")


class WavePage(W.QWidget):
    switch = Signal(int)

    def __init__(self, mode):
        super().__init__()
        self.setStyleSheet(STYLE)
        self.hss = mode == "HSS"
        self.elf = DEFAULT_ELF
        self.options = EXAMPLES if self.hss else RTT_EXAMPLES
        self.demo = False
        root = W.QVBoxLayout(self)
        root.setContentsMargins(0,0,0,0)
        root.setSpacing(8)
        top = box(root,True)
        self.mode_buttons = []
        for index, name in enumerate(PROBE_MODES):
            btn = button(name, partial(self.switch.emit,index))
            btn.setCheckable(name == mode)
            btn.setChecked(name == mode)
            btn.setAutoExclusive(True)
            btn.setMinimumWidth(54)
            top.addWidget(btn)
            self.mode_buttons.append(btn)
        top.addSpacing(6)
        self.preview_hint = preview = label("离线预览")
        preview.setStyleSheet("color:#f0bc87;")
        top.addWidget(preview)
        top.addStretch()
        self.rate = W.QComboBox()
        if self.hss:
            top.addWidget(label("目标采样率"))
            for text,us in (("100 Hz",10000),("500 Hz",2000),("1 kHz",1000),("2 kHz",500),
                            ("5 kHz",200),("10 kHz",100),("20 kHz",50)):
                self.rate.addItem(text,us)
            self.rate.setCurrentIndex(2)
            self.rate.currentIndexChanged.connect(self.preview_rate_changed)
        else:
            top.addWidget(label("上行通道"))
            self.rate.addItem("自动",-1)
            for i in range(16):
                self.rate.addItem(str(i),i)
        self.rate.setFixedWidth(100 if self.hss else 86)
        top.addWidget(self.rate)
        self.run = button("开始预览", self.toggle_demo, "action", "仅显示合成波形，不连接硬件")
        self.run.setMinimumWidth(98)
        top.addWidget(self.run)
        body = W.QHBoxLayout()
        body.setSpacing(8)
        root.addLayout(body,1)
        area = box(body)
        area.setContentsMargins(4, 4, 4, 3)
        area.setSpacing(2)
        self.chart = Traces()
        self.chart.layout_changed.connect(self.sync_layout)
        self.viewport = scroll(self.chart)
        self.chart.scroll_area = self.viewport
        area.addWidget(self.viewport,1)
        side = box(body)
        self.side_box = side.parentWidget()
        self.side_box.setFixedWidth(268)
        if self.hss:
            self.source = button("", self.browse, "sub")
            self.source.setAccessibleName("选择 ELF")
            side.addWidget(self.source)
            self.show_source()
        self.pick = button("参数选择", self.choose, "sub")
        side.addWidget(self.pick)
        channel_box = W.QWidget()
        channel_box.setObjectName("transparent")
        self.lines = W.QVBoxLayout(channel_box)
        self.lines.setContentsMargins(0,0,5,0)
        self.lines.setSpacing(1)
        self.lines.setAlignment(Qt.AlignTop)
        side.addWidget(scroll(channel_box),1)
        divider = W.QFrame()
        divider.setFixedHeight(1)
        divider.setStyleSheet("background:#263240;")
        side.addWidget(divider)
        metrics = W.QGridLayout()
        metrics.setContentsMargins(5, 3, 5, 3)
        metrics.setVerticalSpacing(7)
        self.model, self.swd, self.sample_rate, self.data_rate = (label("—", "metric") for _ in range(4))
        for row, (title, value, hint) in enumerate((
            ("探针型号", self.model, "离线预览未连接 J-Link"),
            ("SWD 频率", self.swd, "连接探针后显示实际 SWD 时钟频率"),
            ("实时采样率", self.sample_rate, "最近一秒生成的模拟样本组数，暂停显示不停止生成"),
            ("等效数据速率", self.data_rate, "按所选字段的有效字节数计算，不含时间戳和协议开销。1 KB = 1000 字节"),
        )):
            caption = label(title)
            value.setAccessibleName(title)
            caption.setToolTip(hint)
            value.setToolTip(hint)
            metrics.addWidget(caption, row, 0)
            metrics.addWidget(value, row, 1, Qt.AlignRight)
        side.addLayout(metrics)
        # Keep drawing near 60 Hz. Samples use elapsed time, independent of repaint jitter.
        self.timer = QTimer(self, interval=16, timeout=self.generate)
        self.timer.setTimerType(Qt.PreciseTimer)
        self.populate([name for name, _ in self.options[:3]])

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self.preview_hint.setVisible(self.width() >= 560)
        self.side_box.setFixedWidth(max(200,min(268,self.width()//3)))

    def show_source(self):
        name = self.source.fontMetrics().elidedText(self.elf.name, Qt.ElideMiddle, 136)
        self.source.setText(f"选择 ELF     {name}")
        self.source.setToolTip(str(self.elf))

    def sync_layout(self):
        for row in self.legend:
            row.sync(row.name in self.chart.hidden)

    def populate(self, names):
        while self.lines.count():
            old = self.lines.takeAt(0).widget()
            old.hide()
            old.deleteLater()
        self.selected = list(names)
        self.legend = []
        self.chart.configure(self.selected)
        for name in self.selected:
            row = WaveField(self.chart, name, self.chart.colors[name])
            row.deselected.connect(self.deselect)
            self.lines.addWidget(row)
            self.legend.append(row)
        self.sync_layout()

    def deselect(self, name):
        if name not in self.selected:
            return
        index = self.selected.index(name)
        self.selected.pop(index)
        row = self.legend.pop(index)
        self.lines.removeWidget(row)
        row.hide()
        row.deleteLater()
        self.chart.deselect(name)
        if self.demo:
            self.preview_rate_changed()

    def browse(self):
        filename, _ = W.QFileDialog.getOpenFileName(
            self, "选择 ELF", str(self.elf), "ELF 文件 (*.elf *.axf *.out)")
        if filename:
            self.elf = Path(filename)
            self.show_source()
            self.choose()

    def choose(self):
        dialog = SymbolPicker(self, self.options, self.selected)
        if dialog.exec() and dialog.chosen != self.selected:
            self.populate(dialog.chosen)
            if self.demo:
                self.start_preview()
        dialog.deleteLater()

    def toggle_demo(self):
        if self.demo:
            self.timer.stop()
            self.demo = False
            self.sample_rate.setText("—")
            self.data_rate.setText("—")
            self.run.setText("开始预览")
        else:
            self.populate(self.chart.names)
            self.start_preview()

    def start_preview(self):
        self.demo = True
        self.run.setText("停止预览")
        self.preview_rate_changed()
        if not self.selected:
            return
        # Fill the initial ten seconds without counting historical points as throughput.
        for times in sample_times(0, 10 * self.preview_hz, self.preview_hz):
            self.append_preview(times)
        self.origin = perf_counter()
        self.start_time = 10.
        self.timer.start()

    def preview_rate_changed(self):
        if not self.demo:
            return
        self.sample_rate.setText("—")
        self.data_rate.setText("—")
        self.preview_indices, self.sample_bytes = channel_selection(self.options, self.selected)
        if not self.selected:
            self.timer.stop()
            return
        self.preview_hz = 1_000_000 // self.rate.currentData() if self.hss else 1000
        rows = self.chart.samples.view()
        self.start_time = rows[-1, 0] + 1 / self.preview_hz if len(rows) else 0.
        self.origin = perf_counter()
        self.total = self.measured = 0
        self.measured_at = 0.

    def generate(self):
        elapsed = perf_counter() - self.origin
        end = int(elapsed * self.preview_hz)
        first = max(self.total, end - self.chart.samples.limit)
        if end > first:
            for times in sample_times(first, end, self.preview_hz, self.start_time):
                self.append_preview(times)
            self.measured += end - first
            self.total = end
        interval = elapsed - self.measured_at
        if interval >= 1.:
            hz = self.measured / interval
            self.sample_rate.setText(f"{hz / 1000:.2f} kHz" if hz >= 999. else f"{hz:.0f} Hz")
            self.data_rate.setText(f"{hz * self.sample_bytes / 1000:.1f} KB/s")
            self.measured_at = elapsed
            self.measured = 0

    def append_preview(self, t):
        self.chart.append(synthesize(t, self.preview_indices, self.hss))
