"""Read-only session requests dispatched on the GUI thread."""
import json
import math
import os
from PySide6.QtCore import QTimer
from PySide6.QtNetwork import QLocalServer
from app.communication import sdo

class SessionRequests(QLocalServer):
    def __init__(self, w):
        super().__init__(w)
        self.pending = None
        self.timer = QTimer(self, singleShot=True)
        self.timer.timeout.connect(lambda: self.finish(error="应答超时，操作结果未知"))
        self.setSocketOptions(QLocalServer.UserAccessOption)
        self.newConnection.connect(self.accept_requests)
        from app.communication.history import History
        self.history = History()
        prefix = "C3MotorRead"
        if not self.listen(f"{prefix}-{os.getpid()}"):
            raise RuntimeError("无法建立会话请求通道")

    def accept_requests(self):
        while self.hasPendingConnections():
            c = self.nextPendingConnection()
            c.setReadBufferSize(4096)
            c.disconnected.connect(c.deleteLater)
            QTimer.singleShot(4000, c, c.abort)
            c.readyRead.connect(lambda c=c: self.receive(c))
            self.receive(c)

    @staticmethod
    def reply(c, **data):
        if c.isOpen():
            c.write(json.dumps(data, allow_nan=False).encode()+b"\n")
            c.disconnectFromServer()

    def receive(self, c):
        if not c.canReadLine():
            return
        c.readyRead.disconnect()
        w = self.parent()
        p = w.parameters
        try:
            msg = json.loads(bytes(c.readLine()))
            op = msg["op"]
            if op not in ("read", "samples"):
                raise ValueError("实机接口只读")
            if (not w.online or
                    w.switching or w.quitting or w.retry_usb or w.iap.active or
                    not w.worker or w.worker.closing.is_set() or msg["node"] != p.node):
                raise ValueError("会话或节点不可用")
            if op == "samples":
                return self.reply(c, **self.history.page(msg.get("stream",""),msg.get("cursor",-1),msg.get("limit",256)),
                                  transport_overwritten=w.worker.samples.overwritten)
            if op == "read" and w.trace_mode:
                raise ValueError("任务采集中，暂不插入 SDO")
            if self.pending or w.busy or p.pending or p.scanning:
                raise ValueError("正在处理其它请求")
            p.read_one(msg["index"])
            if not p.pending:
                raise ValueError(p.status.text())
            key = p.pending
            self.pending = (c,w.worker,op,key)
            self.timer.start(2200)
        except (TypeError,KeyError,ValueError,OverflowError) as e:
            self.reply(c,error=str(e))

    def event_result(self, link, kind, data):
        if not self.pending or self.pending[1] is not link:
            return
        _,_,op,key = self.pending
        if kind == "sdo" and data[0] == key:
            try:
                if data[1] is None:
                    raise ValueError("SDO 超时")
                value = sdo.decode_response(*data)
                if isinstance(value,float) and not math.isfinite(value):
                    raise ValueError("无有效数值")
                self.finish(index=sdo.index_of(key), value=value)
            except ValueError as e:
                self.finish(error=str(e))

    def finish(self, **data):
        c = self.pending[0]
        self.pending = None
        self.timer.stop()
        try:
            self.reply(c,**data)
        except RuntimeError:
            pass  # client disconnected while this operation was outstanding
