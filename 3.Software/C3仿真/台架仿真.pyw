"""Desktop launcher. The CLI server remains usable without Qt."""
import sys
import threading
import time
import traceback

from PySide6 import QtWidgets as W
from PySide6.QtCore import Qt, QTimer, Signal
from PySide6.QtGui import QIcon
from server import run, SESSION, HERE


class Monitor(W.QWidget):
    stopped = Signal(str)

    def __init__(self):
        super().__init__()
        self.server = None
        self.closing = self.finished = False
        self.setWindowTitle("C3 台架仿真")
        icon = HERE.parent/"电机测试软件"/"app/assets/motor.ico"
        if icon.is_file():
            self.setWindowIcon(QIcon(str(icon)))
        self.setWindowFlags(Qt.Window | Qt.WindowMinimizeButtonHint | Qt.WindowCloseButtonHint)
        self.setStyleSheet("""
            QWidget {background:#10151c;color:#edf3fa;font:13px 'Microsoft YaHei UI'}
            QLabel#state {font-size:15px;font-weight:600}
            QLabel#detail {color:#a4b5c8}
            QPushButton {background:#262028;color:#ffb4ad;border:1px solid #613e44;
                         border-radius:6px;padding:8px 12px}
            QPushButton:hover {background:#41262c}
            QPushButton:pressed {background:#552d31}
        """)
        row = W.QHBoxLayout(self)
        row.setContentsMargins(17,14,16,14)
        row.setSpacing(15)
        info = W.QVBoxLayout()
        info.setSpacing(4)
        self.state = W.QLabel("●  正在启动",objectName="state")
        self.detail = W.QLabel("正在加载仿真模型",objectName="detail")
        info.addWidget(self.state)
        info.addWidget(self.detail)
        row.addLayout(info,1)
        self.stop = W.QPushButton("停止仿真")
        self.stop.clicked.connect(self.close)
        row.addWidget(self.stop)
        self.setFixedSize(max(316,self.sizeHint().width()),self.sizeHint().height())
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(250)
        self.stopped.connect(self.on_stopped)
        self.thread = threading.Thread(target=self.serve)
        self.thread.start()

    def serve(self):
        try:
            run(on_ready=self.ready)
        except Exception:
            SESSION.parent.mkdir(exist_ok=True)
            (SESSION.parent/"startup.log").write_text(traceback.format_exc(),encoding="utf8")
            self.stopped.emit("启动或运行失败，请查看 startup.log")
        else:
            self.stopped.emit("已有仿真实例在运行" if self.server is None else "")

    def ready(self, server):
        self.server = server

    def refresh(self):
        s = self.server
        if not s:
            return
        if self.closing:
            self.timer.stop()
            threading.Thread(target=s.shutdown,daemon=True).start()
            return
        live = time.perf_counter_ns()-s.clock < 1_000_000_000
        self.state.setText("●  仿真运行中" if live else "●  仿真未响应")
        self.state.setStyleSheet("color:#66dfbe" if live else "color:#ffbd75")
        self.detail.setText("上位机已连接" if s.owner is not None else "等待上位机连接")

    def closeEvent(self, event):
        if self.finished:
            return
        event.ignore()
        if not self.closing:
            self.closing = True
            self.stop.setEnabled(False)
            self.state.setText("正在停止")
            self.detail.setText("等待仿真退出")
            self.refresh()

    def on_stopped(self, message):
        self.finished = True
        self.timer.stop()
        if not message or self.closing:
            self.close()
        else:
            self.state.setText("未启动新实例")
            self.detail.setText(message)
            self.stop.setText("关闭")
            self.adjustSize()


if __name__ == "__main__":
    app = W.QApplication(sys.argv)
    monitor = Monitor()
    monitor.show()
    sys.exit(app.exec())
