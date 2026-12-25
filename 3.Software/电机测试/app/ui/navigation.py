"""Navigation and CAN connection state shared by all pages."""
import ctypes
from ctypes import wintypes
import sys

from PySide6 import QtWidgets as W
from PySide6.QtCore import QPoint, QSize, Qt, QTimer, Signal
from PySide6.QtGui import QIcon, QPixmap


PANELS = (
    ("control", "电机控制", '<path d="M2 5h2m4 0h10M2 15h10m4 0h2"/>'
                         '<circle cx="6" cy="5" r="2"/><circle cx="14" cy="15" r="2"/>'),
    ("parameters", "参数读写", '<path d="M3 4h1m4 0h9M3 10h1m4 0h9M3 16h1m4 0h9"/>'),
    ("iap", "IAP 升级", '<path d="M10 13V2m-5 5 5-5 5 5M3 12v5h14v-5"/>'),
    ("flash", "批量烧录", '<path d="M5 5h10v10H5zM8 1v4m4-4v4M8 15v4m4-4v4M1 8h4m-4 4h4m10-4h4m-4 4h4"/>'),
    ("probe", "J-Link", '<path d="M1 11h4l3-8 4 14 3-8h4"/>'),
    ("test", "电机测试", '<path d="M3 15a8 8 0 1 1 14 0M10 11l4-5M5 16h10"/><circle cx="10" cy="11" r="1"/>'),
)


def _icon(paths):
    icon = QIcon()
    for state, color in ((QIcon.Off, "#9dafc3"), (QIcon.On, "#92dcd8")):
        svg = (f'<svg xmlns="http://www.w3.org/2000/svg" width="48" height="48" '
               f'viewBox="0 0 20 20" fill="none" stroke="{color}" stroke-width="1.7" '
               f'stroke-linecap="round" stroke-linejoin="round">{paths}</svg>')
        pixmap = QPixmap()
        pixmap.loadFromData(svg.encode(), "SVG")
        icon.addPixmap(pixmap, QIcon.Normal, state)
    return icon


class PanelTabs(W.QTabBar):
    """Drag a tab clear of the strip. Ordinary clicks still switch pages."""
    detach_requested = Signal(int, QPoint)

    def __init__(self):
        super().__init__()
        self.pressed = -1
        self.preview = None

    def mousePressEvent(self, event):
        self.pressed = self.tabAt(event.position().toPoint()) if event.button() == Qt.LeftButton else -1
        self.origin = event.globalPosition().toPoint()
        super().mousePressEvent(event)

    def outside(self, event):
        return (self.pressed >= 0 and sum(self.isTabVisible(i) for i in range(self.count())) > 1
                and (event.globalPosition().toPoint()-self.origin).manhattanLength() >= W.QApplication.startDragDistance()
                and not self.rect().adjusted(-5, -5, 5, 5).contains(event.position().toPoint()))

    def mouseMoveEvent(self, event):
        if event.buttons() & Qt.LeftButton and self.outside(event):
            if self.preview is None:
                self.preview = W.QRubberBand(W.QRubberBand.Rectangle)
                self.preview.resize(self.tabRect(self.pressed).size())
            self.preview.move(event.globalPosition().toPoint() - QPoint(16, 12))
            self.preview.show()
            return
        self.clear_preview()
        super().mouseMoveEvent(event)

    def clear_preview(self):
        if self.preview is not None:
            self.preview.hide()
            self.preview.deleteLater()
            self.preview = None

    def mouseReleaseEvent(self, event):
        detach = event.button() == Qt.LeftButton and self.outside(event)
        index, self.pressed = self.pressed, -1
        self.clear_preview()
        super().mouseReleaseEvent(event)
        if detach:
            self.detach_requested.emit(index, event.globalPosition().toPoint())


class FloatingPanel(W.QWidget):
    """Host one existing page. Only the main window owns the transport."""
    returned = Signal()

    def __init__(self, owner, title, page, point):
        super().__init__()
        self.setAttribute(Qt.WA_DeleteOnClose)
        self.setWindowTitle(f"{title} · {owner.windowTitle()}")
        self.setWindowIcon(owner.windowIcon())
        self.setStyleSheet(owner.styleSheet())
        layout = W.QVBoxLayout(self)
        layout.setContentsMargins(8, 8, 8, 8)
        layout.addWidget(page)
        page.show()
        self.setMinimumSize(480, 310)
        screen = W.QApplication.screenAt(point) or owner.screen()
        bounds = screen.availableGeometry()
        self.resize(min(owner.width(), bounds.width()-18), min(owner.height()-45, bounds.height()-50))
        self.move(max(bounds.left(), min(point.x()-90, bounds.right()-self.width()-15)),
                  max(bounds.top(), min(point.y()-16, bounds.bottom()-self.height()-40)))
        if sys.platform == "win32" and W.QApplication.platformName() == "windows":
            dark = ctypes.c_int(1)
            ctypes.windll.dwmapi.DwmSetWindowAttribute(ctypes.c_void_p(int(self.winId())), 20,
                                                       ctypes.byref(dark), ctypes.sizeof(dark))

    def nativeEvent(self, kind, message):
        # Intercept only WM_NCLBUTTONDBLCLK on HTCAPTION, not resize borders.
        if sys.platform == "win32" and bytes(kind) == b"windows_generic_MSG":
            msg = wintypes.MSG.from_address(int(message))
            if msg.message == 0x00A3 and msg.wParam == 2:
                QTimer.singleShot(0, self.close)
                return True, 0
        return super().nativeEvent(kind, message)

    def mouseDoubleClickEvent(self, event):
        if event.button() == Qt.LeftButton:
            event.accept()
            QTimer.singleShot(0, self.close)
        else:
            super().mouseDoubleClickEvent(event)

    def closeEvent(self, event):
        self.returned.emit()
        event.accept()


class PanelBar(W.QFrame):
    """Connection state is shared, even when the control column is hidden."""

    def __init__(self):
        super().__init__()
        self.setObjectName("panelBar")
        layout = W.QHBoxLayout(self)
        layout.setContentsMargins(5, 4, 12, 4)
        layout.setSpacing(10)
        self.tabs = PanelTabs()
        self.tabs.setAccessibleName("功能面板")
        self.tabs.setFocusPolicy(Qt.TabFocus)
        self.tabs.setExpanding(False)
        self.tabs.setDrawBase(False)
        self.tabs.setIconSize(QSize(16, 16))
        self.tabs.setCursor(Qt.PointingHandCursor)
        for key, title, paths in PANELS:
            index = self.tabs.addTab(_icon(paths), title)
            self.tabs.setTabData(index, key)
            self.tabs.setTabToolTip(index, "拖出标签独立显示，双击窗口标题栏收回")
        layout.addWidget(self.tabs)
        layout.addStretch()
        self.choice = W.QComboBox()
        self.choice.setAccessibleName("选择节点")
        self.choice.hide()
        layout.addWidget(self.choice)
        self.dot = W.QFrame()
        self.dot.setFixedSize(7, 7)
        layout.addWidget(self.dot)
        self.status = W.QLabel()
        self.status.setTextFormat(Qt.PlainText)
        self.status.setObjectName("drive")
        layout.addWidget(self.status)
        self._current = None

    def resizeEvent(self, event):
        super().resizeEvent(event)
        narrow = self.width()<730
        if narrow != getattr(self,"narrow",False):
            self.narrow = narrow
            for i,(_,_,paths) in enumerate(PANELS):
                self.tabs.setTabIcon(i, QIcon() if narrow else _icon(paths))
        compact = self.width()<950
        if compact != getattr(self,"compact",None):
            self.compact = compact
            self.tabs.setStyleSheet("QTabBar::tab {padding:0 5px;margin-right:1px;font-size:12px;}" if compact else "")
            self.layout().setSpacing(4 if compact else 10)

    def set_status(self, message, color):
        if self._current == (message, color):
            return
        self._current = message, color
        self.dot.setStyleSheet(f"background:{color}; border-radius:3px;")
        self.status.setText(message)
