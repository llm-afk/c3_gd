"""C3 firmware selection and device-confirmed progress."""
from pathlib import Path
from PySide6 import QtWidgets as W
from PySide6.QtCore import Qt
from app.communication.iap import CAPACITY, validate


class UpgradePanel(W.QWidget):
    def __init__(self, get_link):
        super().__init__()
        self.get_link = get_link
        self.active = False
        self.node = self.image = None
        layout = W.QVBoxLayout(self)
        layout.setContentsMargins(20, 32, 20, 20)
        card = W.QFrame()
        card.setObjectName("panel")
        card.setMaximumWidth(720)
        card.setMinimumWidth(360)
        layout.addWidget(card)
        layout.setAlignment(Qt.AlignTop | Qt.AlignHCenter)
        self.setAcceptDrops(True)
        box = W.QVBoxLayout(card)
        box.setContentsMargins(16, 16, 16, 14)
        box.setSpacing(12)
        row = W.QHBoxLayout()
        row.setSpacing(8)
        self.file = W.QLineEdit()
        self.file.setReadOnly(True)
        self.file.setAcceptDrops(False)
        self.file.setPlaceholderText("拖入 C3 App 固件 (.bin)")
        self.file.setStyleSheet(
            "QLineEdit{background:#0e1116;border:1px solid #2c3642;padding:0 10px;border-radius:5px}"
            "QLineEdit[drag=true]{background:#162e32;border:1px solid #71d6cb}")
        self.choose = W.QPushButton("选择固件")
        self.choose.clicked.connect(self.select_file)
        row.addWidget(self.file, 1)
        row.addWidget(self.choose)
        box.addLayout(row)
        self.bar = W.QProgressBar()
        self.bar.setTextVisible(False)
        self.bar.setRange(0, 100)
        self.bar.setValue(0)
        self.bar.setFixedHeight(7)
        self.bar.setStyleSheet("QProgressBar{background:#26313c;border:0;border-radius:3px}"
                               "QProgressBar::chunk{background:#71d6cb;border-radius:3px}")
        meter = W.QHBoxLayout()
        meter.setSpacing(10)
        meter.addWidget(self.bar, 1)
        self.percent = W.QLabel("0%")
        self.percent.setStyleSheet("color:#87ded7;font-weight:600")
        self.percent.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        self.percent.setMinimumWidth(self.percent.fontMetrics().horizontalAdvance("100%") + 6)
        self.bar.valueChanged.connect(lambda n: self.percent.setText(f"{n}%"))
        meter.addWidget(self.percent)
        box.addLayout(meter)
        self.start = W.QPushButton("开始升级")
        self.start.setMinimumWidth(100)
        self.start.setStyleSheet("QPushButton{color:#a1e6e1;background:#1b3037;border:1px solid #376266}"
                                 "QPushButton:hover{background:#24424a}"
                                 "QPushButton:disabled{color:#82939e;background:#172027;border-color:#30353d}")
        self.start.clicked.connect(self.begin)
        row.addWidget(self.start)
        for widget in (self.file, self.choose, self.start):
            widget.setFixedHeight(36)
        self.note = W.QLabel()
        self.note.setTextFormat(Qt.PlainText)
        self.note.setWordWrap(True)
        self.note.hide()
        box.addWidget(self.note)
        self.bind(None)

    def _drag_style(self, on):
        self.file.setProperty("drag", on)
        self.file.style().unpolish(self.file)
        self.file.style().polish(self.file)
        self.file.update()

    def _firmware_path(self, event):
        urls = event.mimeData().urls()
        if (self.active or len(urls) != 1 or not urls[0].isLocalFile()
                or not event.possibleActions() & Qt.CopyAction):
            return None
        path = Path(urls[0].toLocalFile())
        return path if path.suffix.lower() == ".bin" and path.is_file() else None

    def dragEnterEvent(self, event):
        if self._firmware_path(event) is None:
            event.ignore()
            return
        self._drag_style(True)
        event.setDropAction(Qt.CopyAction)
        event.accept()

    def dragLeaveEvent(self, event):
        self._drag_style(False)
        event.accept()

    def dropEvent(self, event):
        self._drag_style(False)
        path = self._firmware_path(event)
        if path is None:
            event.ignore()
            return
        event.setDropAction(Qt.CopyAction)
        event.accept()
        self.load(path)

    def _message(self, text):
        self.note.setText(text)
        self.note.setVisible(bool(text))

    def bind(self, node):
        if self.active and node != self.node:
            self.finish(self.bar.value(), "连接中断，升级结果未知。请检查设备状态")
        self.node = node
        self.start.setToolTip(f"Node ID {node} · 静止轻载时可能自动失能，未保存参数重启后丢失" if node else "未连接")
        self.start.setEnabled(bool(node and self.image and not self.active))

    def clear_image(self):
        self.image = None
        self.file.clear()
        self.file.setToolTip("")
        self.finish(0, "")

    def select_file(self):
        path, _ = W.QFileDialog.getOpenFileName(self, "选择固件", "", "C3 App (*.bin)")
        if path:
            self.load(Path(path))

    def load(self, path):
        if self.active:
            return
        self.image = None
        self.file.setText(path.name)
        self.file.setToolTip(str(path))
        self.file.setCursorPosition(0)
        try:
            with path.open("rb") as file:
                image = file.read(CAPACITY + 1)
            crc = validate(image)
        except (OSError, ValueError) as exc:
            self.finish(0, str(exc))
            return
        self.image = image
        self.file.setToolTip(f"{path}\n{len(image):,} B    CRC32  {crc:08X}")
        self.finish(0, "")

    def begin(self):
        link = self.get_link()
        if not link or not self.image or not self.node or self.active:
            self._message("连接不可用或有操作正在进行")
            return
        self.active = True
        self.choose.setEnabled(False)
        self.start.setEnabled(False)
        self.progress(0)
        self._message("")
        link.upgrade(self.node, self.image)

    def progress(self, value):
        self.bar.setValue(value)
        self.start.setText("校验中" if value == 99 else "升级中")

    def finish(self, value, message):
        self.active = False
        self.choose.setEnabled(True)
        self.bar.setValue(value)
        self.start.setText("开始升级")
        self._message(message)
        self.bind(self.node)
