"""C3 object dictionary. Only button clicks start a transfer."""
from decimal import Decimal, InvalidOperation
from functools import partial

import numpy as np
from PySide6 import QtWidgets as W
from PySide6.QtCore import Qt, Signal
from PySide6.QtGui import QColor

from app.communication import sdo


ACCENT = "#92dcd8"
MUTED = "#95a7bc"
WARN = "#ffafa7"
CALIBRATION_KEYS = {0x2250, 0x2251, 0x2253, 0x2254}
HINTS = {
    0x2040: "范围 1～127。修改成功后自动重启并重新探测。",
    0x2200: "按相电流峰值计算的 dq 电流矢量上限，最大 100 A。",
    0x2201: "调制比大于 0 且不超过 1。",
    0x2205: "输出轴扭矩指令上限，单位 N·m。位置、速度和前馈合成后双向限幅。",
    0x2206: "0 正向，1 反向。MIT 位置、速度、扭矩的指令和反馈同步反向。",
    0x2207: "0～500 ns，默认 200 ns。仅用于估算补偿电压，不改变 PWM 死区。请按实测填写。",
    0x2208: "1 开启，0 关闭。默认开启，按 0x2207 的时间补偿。",
    0x2210: "500～4000 Hz，默认 2000。PI 反馈与通用相电流峰值保护共用截止频率。ADC 看门狗独立。",
    0x2211: "100～1000 Hz，默认 100。同时影响母线保护和电压归一化。",
    0x2212: "50～400 Hz，默认 100。影响过温与无效状态上报。",
    0x2213: "50～400 Hz，默认 100。影响过温与无效状态上报。",
    0x2250: "转子极对数 3～50。修改后需重新校准。双向校准固定机械转速 600 rpm，电频率为极对数 × 10 Hz。",
    0x2252: "A/B 补偿角二阶 PLL，默认 100 Hz。用于 MIT 速度反馈和电角速度前馈，CAN 直接回传折算速度。",
    0x2204: "逆 Park 角度超前补偿，单位秒。默认 0，最大 0.0002 秒。",
    0x2226: "当前固件支持类型 1。",
    0x2270: "电机 NTC 过温关桥阈值，单位 °C，上限 150。",
    0x2271: "驱动器 NTC 过温关桥阈值，单位 °C，上限 100。",
    0x2279: "单位 V，默认 20，最低 20，须低于过压阈值。",
    0x227A: "单位 V，默认 70，最高 70，须高于欠压阈值。",
}

STYLE = """
QFrame#parameters {background:#11161e;border:1px solid #263240;border-radius:7px;}
QFrame#parameters QLabel {background:transparent;}
QFrame#parameters QLineEdit {background:#151e28;color:#e3eaf3;border:1px solid #303e4c;
    border-radius:4px;padding:3px 8px;selection-background-color:#326162;}
QLineEdit#value {font:10pt Consolas;}
QFrame#parameters QTableWidget {background:#11161e;
    border:0;outline:0;}
QFrame#parameters QTableWidget::item:hover {background:#11161e;}
QFrame#parameters QHeaderView::section {background:#1a2330;color:#a8b9cc;border:0;
    border-bottom:1px solid #2a3645;padding:0 8px;font-size:12px;}
QFrame#parameters QHeaderView {background:#1a2330;}
QFrame#parameters QScrollBar:vertical {background:#11161e;width:10px;}
QFrame#parameters QScrollBar::handle:vertical {background:#394858;min-height:32px;border-radius:4px;}
QFrame#parameters QScrollBar::handle:vertical:hover {background:#516379;}
QFrame#parameters QScrollBar::add-line:vertical, QFrame#parameters QScrollBar::sub-line:vertical {height:0;}
QFrame#parameters QScrollBar::add-page:vertical, QFrame#parameters QScrollBar::sub-page:vertical {background:none;}
QFrame#parameters QWidget#cell {background:transparent;}
QFrame#parameters QPushButton {min-height:22px;padding:4px 11px;}
QFrame#parameters QPushButton#read, QFrame#parameters QPushButton#write {
    min-height:22px;padding:3px 12px;font-size:13px;
    background:#1d2026;border-color:#30353d;color:#e3e6eb;}
QFrame#parameters QPushButton#batch {
    background:#1b3037;border-color:#30525a;color:#a1e6e1;}
QFrame#parameters QPushButton#batch:hover {
    background:#24444b;border-color:#4f8182;}
QFrame#parameters QPushButton#batch:pressed {background:#16282d;}
"""


def format_value(entry, value):
    if entry.kind == "float32":
        # Shortest round-trippable text for the value that was actually read.
        return str(np.float32(value))
    if entry.index in (0x2002, 0x2100, 0x2110, 0x2111, 0x211C, 0x211D, 0x2504, 0x2505, 0x2506, 0x2507):
        return f"0x{value:0{entry.size*2}X}"
    return str(value)


def parse_input(entry, text):
    text = text.strip()
    if not text:
        raise ValueError("请先输入要写入的数值")
    try:
        if "_" in text:
            raise ValueError
        if entry.kind == "float32":
            value = float(text)
            if value == 0 and Decimal(text) != 0:
                raise ValueError
            return value
        return int(text, 16 if text.lower().startswith("0x") else 10)
    except (ValueError, InvalidOperation):
        raise ValueError("请输入有效数值" if entry.kind == "float32" else "请输入整数") from None


def button(text, action, name=""):
    btn = W.QPushButton(text)
    btn.setObjectName(name)
    btn.setCursor(Qt.PointingHandCursor)
    btn.clicked.connect(lambda: action())
    return btn


def cell():
    widget = W.QWidget()
    widget.setObjectName("cell")
    layout = W.QHBoxLayout(widget)
    layout.setContentsMargins(6, 0, 6, 0)
    layout.setSpacing(6)
    return widget, layout


class ValueField(W.QLineEdit):
    """The editor holds only the displayed value, never a transfer status."""
    def __init__(self, entry, hint):
        super().__init__()
        self.setObjectName("value")
        self.setAccessibleName(entry.name + " 数值")
        self.setToolTip(hint)
        self.setAlignment(Qt.AlignCenter)
        self.setFixedHeight(30)
        self._select_on_release = False
        self._style = ""
        self.textEdited.connect(self.edited)

    def focusInEvent(self, event):
        super().focusInEvent(event)
        self._select_on_release = event.reason() == Qt.FocusReason.MouseFocusReason
        if not self._select_on_release:
            self.selectAll()

    def mouseReleaseEvent(self, event):
        super().mouseReleaseEvent(event)
        if self._select_on_release and event.button() == Qt.LeftButton and not self.hasSelectedText():
            self.selectAll()
        self._select_on_release = False

    def _set_style(self, style):
        # Resetting even the same style forces Qt to repolish a cell.
        if self._style != style:
            self._style = style
            self.setStyleSheet(style)

    def edited(self):
        self.setPlaceholderText("")
        self._set_style("color:#ffffff;")

    def show_value(self, text=""):
        self.setText(text)
        self.setPlaceholderText("")
        self._set_style(f"color:{ACCENT};" if text else "")

    def warn(self, reason):
        # Preserve an unconfirmed draft on failure. Never parse a warning as data.
        self.setPlaceholderText(reason)
        self._set_style(f"color:{WARN}; border-color:#874b49;")


class ParameterPanel(W.QFrame):
    session_changed = Signal()
    write_done = Signal(bytes, bool)

    def __init__(self, get_link):
        super().__init__()
        self.setObjectName("parameters")
        self.setStyleSheet(STYLE)
        self.get_link = get_link
        self.node = self.pending = None
        self.scanning = False
        self.failed = 0
        self.values = {}
        root = W.QVBoxLayout(self)
        root.setContentsMargins(12, 10, 12, 8)
        root.setSpacing(9)
        tools = W.QHBoxLayout()
        tools.setSpacing(9)
        root.addLayout(tools)
        self.status = W.QLabel()
        self.status.setTextFormat(Qt.PlainText)
        self.status.setWordWrap(True)
        tools.addWidget(self.status, 1)
        self.batch = button("一键读取", self.read_all, "batch")
        self.batch.setToolTip("按 Index 顺序读取本页参数，回读值会覆盖未写入的修改。写入参数会自动保存到驱动器。")
        tools.addWidget(self.batch)

        self.table = W.QTableWidget(len(sdo.VISIBLE), 6)
        root.addWidget(self.table, 1)
        self.table.setHorizontalHeaderLabels(["Index", "参数名称", "类型", "权限", "数值", "操作"])
        self.table.setEditTriggers(W.QAbstractItemView.NoEditTriggers)
        self.table.setSelectionMode(W.QAbstractItemView.NoSelection)
        self.table.setFocusPolicy(Qt.NoFocus)
        self.table.setVerticalScrollMode(W.QAbstractItemView.ScrollPerPixel)
        self.table.setShowGrid(False)
        self.table.setWordWrap(False)
        self.table.verticalHeader().hide()
        self.table.verticalHeader().setDefaultSectionSize(42)
        header = self.table.horizontalHeader()
        header.setFixedHeight(32)
        header.setSectionResizeMode(W.QHeaderView.Fixed)
        self.table.setHorizontalScrollMode(W.QAbstractItemView.ScrollPerPixel)
        header.setSectionResizeMode(1, W.QHeaderView.Stretch)
        for col, size in enumerate((90, 0, 96, 76, 182, 168)):
            if size:
                self.table.setColumnWidth(col, size)
        self.table.horizontalHeaderItem(1).setTextAlignment(Qt.AlignLeft | Qt.AlignVCenter)
        for row, entry in enumerate(sdo.VISIBLE.values()):
            self.make_row(row, entry)

    def resizeEvent(self, event):
        super().resizeEvent(event)
        small=self.width()<820
        if small==getattr(self,"compact",None):
            return
        self.compact=small
        header=self.table.horizontalHeader()
        header.setSectionResizeMode(1, W.QHeaderView.Fixed if small else W.QHeaderView.Stretch)
        for col,width in enumerate((72,146,75,57,125,144) if small else (90,0,96,76,182,168)):
            if width:
                self.table.setColumnWidth(col,width)
        self.table.verticalHeader().setDefaultSectionSize(36 if small else 42)

    def make_row(self, row, entry):
        i = entry.index
        hint = HINTS.get(i, "")
        if i in CALIBRATION_KEYS:
            hint += "更改后需要重新校准编码器。"
        kind = "float" if entry.kind == "float32" else entry.kind
        access = "RW" if entry.writable else "RO"
        for col, text in enumerate((f"0x{i:04X}", entry.name, kind, access)):
            item = W.QTableWidgetItem(text)
            item.setTextAlignment((Qt.AlignLeft if col == 1 else Qt.AlignCenter) | Qt.AlignVCenter)
            if col != 1:
                item.setForeground(QColor(MUTED))
            item.setToolTip(hint)
            self.table.setItem(row, col, item)
        editor, box = cell()
        field = ValueField(entry, hint)
        box.addWidget(field)
        self.values[i] = field
        self.table.setCellWidget(row, 4, editor)

        actions, layout = cell()
        layout.addWidget(button("读取", partial(self.read_one, i), "read"), 1)
        layout.addWidget(button("写入", partial(self.write_one, i), "write"), 1)
        self.table.setCellWidget(row, 5, actions)

    def message(self, text, color=MUTED):
        style = f"font-size:12px;color:{color};"
        if self.status.styleSheet() != style:
            self.status.setStyleSheet(style)
        self.status.setText(text)

    def bind(self, node):
        # Values, writes and confirmations never cross device/session boundaries.
        self.interrupt()
        self.node = node
        self.session_changed.emit()
        for field in self.values.values():
            field.show_value()
        self.message("")

    def interrupt(self):
        if self.pending and sdo.index_of(self.pending) in self.values:
            field = self.values[sdo.index_of(self.pending)]
            field.setReadOnly(False)
            field.warn("未确认")
            self.message("参数请求已中断，请重新读取确认。", WARN)
        pending, self.pending = self.pending, None
        self.finish_scan("cancelled")
        if pending and pending[0] != 0x40:
            self.write_done.emit(pending, False)

    def ready(self):
        if self.pending or self.scanning:
            self.message("请等待当前请求完成。")
            return False
        if self.node is None:
            self.message("未连接驱动器，未发送请求。")
            return False
        return True

    def submit(self, request):
        link = self.get_link()
        index = sdo.index_of(request)
        if not link:
            self.message("通信不可用或控制请求尚未完成。", WARN)
            return
        link.parameter(request)
        self.pending = request
        if index not in self.values:
            return
        verb = "读取" if request[0] == 0x40 else "写入"
        self.values[index].setReadOnly(True)
        self.message(f"正在{verb} 0x{index:04X}    {sdo.ENTRIES[index].name}")

    def read_one(self, index):
        if self.ready():
            self.submit(sdo.read_request(index))

    def write_one(self, index):
        if not self.ready():
            return
        try:
            value = parse_input(sdo.ENTRIES[index], self.values[index].text())
            request = sdo.write_request(index, value)
        except ValueError as error:
            self.message(f"0x{index:04X}    {error}", WARN)
            return
        self.values[index].edited()
        self.submit(request)

    def read_all(self):
        if self.scanning:
            self.cancel_scan()
            return
        if not self.ready():
            return
        link = self.get_link()
        if not link:
            self.message("通信不可用或控制请求尚未完成。", WARN)
            return
        self.scanning = True
        self.failed = 0
        self.batch.setText("停止读取")
        self.message("正在按 Index 顺序读取全部参数…")
        for field in self.values.values():
            field.setReadOnly(True)
        link.read_all()

    def cancel_scan(self):
        if self.scanning:
            link = self.get_link()
            if link:
                link.cancel_read_all()

    def scan_result(self, request, reply):
        if not self.scanning:
            return
        i = sdo.index_of(request)
        if reply is None:
            self.values[i].warn("超时")
            self.message(f"0x{i:04X}    读取超时，已停止。", WARN)
            return
        try:
            value = sdo.decode_response(request, reply)
        except ValueError:
            self.failed += 1
            self.values[i].warn("读取失败")
        else:
            self.values[i].show_value(format_value(sdo.ENTRIES[i], value))

    def finish_scan(self, reason):
        if not self.scanning:
            return
        self.scanning = False
        for field in self.values.values():
            field.setReadOnly(False)
        self.batch.setText("一键读取")
        if reason == "busy":
            self.message("当前请求尚未完成，请稍后读取。", WARN)
        elif reason != "timeout":
            state = "读取完成" if reason == "complete" else "读取已停止"
            self.message(f"{state}    {self.failed} 项读取失败" if self.failed else state)

    def complete(self, request, reply):
        if request != self.pending:
            return
        self.pending = None
        if request[0] == 0x40 and sdo.index_of(request) not in self.values:
            return
        ok = self._display_reply(request, reply)
        if request[0] != 0x40:
            self.write_done.emit(request, bool(ok))

    def _display_reply(self, request, reply):
        i = sdo.index_of(request)
        field = self.values[i]
        field.setReadOnly(False)
        label = f"0x{i:04X}    {sdo.ENTRIES[i].name}"
        if reply is None:
            field.warn("未确认")
            self.message(f"{label}    未收到有效应答，请重新读取确认。", WARN)
            return
        try:
            value = sdo.decode_response(request, reply)
        except ValueError as error:
            field.warn("读取失败" if request[0] == 0x40 else "未确认")
            self.message(f"{label}    {error}", WARN)
            return
        if request[0] == 0x40:
            field.show_value(format_value(sdo.ENTRIES[i], value))
            self.message(f"{label}    已读取", ACCENT)
        else:
            # A write ACK carries no device value. Only an explicit read replaces the text.
            self.message(f"{label}    写入成功", ACCENT)
            return True
