"""Read requests and simulation-only commands, dispatched on the GUI thread."""
import json
import math
import os
from contextlib import ExitStack
from PySide6.QtCore import QTimer, QSignalBlocker
from PySide6.QtNetwork import QLocalServer
from app.communication import drive_status as drive, sdo

ACTIONS = {k: getattr(drive, k.upper()) for k in
           ("enable", "disable", "calibrate", "identify", "zero", "clear")}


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
        prefix = "C3MotorSim" if w.simulation else "C3MotorRead"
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
            if not w.simulation and op not in ("read", "samples"):
                raise ValueError("实机接口只读")
            if (not w.online or (w.simulation and w.serial != "C3-SIM") or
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
            key = None
            if op == "mit":
                values = msg["values"]
                if len(values) != 5 or not all(f.minimum() <= v <= f.maximum()
                                               for f,v in zip(w.fields,values)):
                    raise ValueError("MIT 目标超出界面范围")
                with ExitStack() as stack:
                    for f,slider,v in zip(w.fields,w.sliders,values):
                        stack.enter_context(QSignalBlocker(f))
                        stack.enter_context(QSignalBlocker(slider))
                        f.setValue(v)
                        slider.setValue(round(f.value()*10**f.decimals()))
                w.publish()
                return self.reply(c, published=w.values())
            if op == "action":
                key = drive.NAMES[ACTIONS[msg["action"]]]
                w.request(ACTIONS[msg["action"]])
                if not w.busy:
                    raise ValueError("未发送控制字")
            elif op in ("read","write"):
                idx = msg["index"]
                if op == "read":
                    p.read_one(idx)
                else:
                    if idx == 0x2002:
                        raise ValueError("控制字请用 sim_motor_action")
                    if idx not in p.values:
                        raise ValueError("当前参数页没有此写入项")
                    p.values[idx].setText(str(msg["value"]))
                    p.write_one(idx)
                if not p.pending:
                    raise ValueError(p.status.text())
                key = p.pending
            elif op == "bench":
                load, volts = msg["load_nm"], msg["volts"]
                if not (0 <= load <= 500 and 0 <= volts <= 100):
                    raise ValueError("仿真输入越界")
                w.worker.sim_bench(dict(mode=int(load>0), target=load, volts=volts))
            else:
                raise ValueError("未知请求")
            self.pending = (c,w.worker,op,key)
            self.timer.start(2200)
        except (TypeError,KeyError,ValueError,OverflowError) as e:
            self.reply(c,error=str(e))

    def event_result(self, link, kind, data):
        if not self.pending or self.pending[1] is not link:
            return
        _,_,op,key = self.pending
        if op == "bench" and kind == "sim_bench":
            if "mode" in data:
                data["load_mode"] = data.pop("mode")
            self.finish(**data)
        elif op == "action" and kind == "done":
            self.finish(accepted=data == key+"请求已受理", message=data)
        elif op in ("read","write") and kind == "sdo" and data[0] == key:
            try:
                if data[1] is None:
                    raise ValueError("SDO 超时")
                value = sdo.decode_response(*data)
                if isinstance(value,float) and not math.isfinite(value):
                    raise ValueError("无有效数值")
                self.finish(index=sdo.index_of(key), **({"value":value} if op=="read" else {"accepted":True}))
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
