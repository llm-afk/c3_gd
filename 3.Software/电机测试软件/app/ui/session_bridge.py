"""Qt owns all device state. One bounded, read-only message per local connection."""
import json
from app.communication.bench_view import bench_snapshot
import os
from time import perf_counter_ns
from PySide6.QtNetwork import QLocalServer


def snapshot(w):
    now = perf_counter_ns()
    age = round((now - int(w.last*1e9))/1e6, 2) if w.last else None
    live = w.online and not w.switching and not w.iap.active and not w.quitting
    task = getattr(w,"trace_mode",0)
    feedback = None
    if live and not task and age is not None and 0 <= age < 200 and w.values_rx is not None:
        p, v, t, motor, driver, mask = map(float, w.values_rx)
        feedback = dict(position_rad=p, speed_rad_s=v, torque_nm=t,
                        motor_c=motor if motor > -3276.8 else None,
                        driver_c=driver if driver > -3276.8 else None,
                        fault_mask=int(mask) if mask >= 0 else None)
    return dict(schema=1, pid=os.getpid(), mode="simulation" if w.simulation else "hardware",
                observed_ns=now, feedback_ns=int(w.last*1e9) if feedback else None, online=w.online, switching=w.switching,
                node=w.parameters.node if w.online and not w.switching else None,
                detected_ids=[w.choice.itemData(i) for i in range(1,w.choice.count())],
                periodic_pdo=("calibration" if task==241 else "identification" if task else "mit") if live else None,
                pdo_age_ms=age if live and not task else None, feedback=feedback,
                pdo_tx_rx_hz=w.rate if live and feedback else None,
                sdo_busy=bool(w.parameters.pending or w.parameters.scanning),
                iap=dict(active=w.iap.active, percent=max(0,w.iap.bar.value()), message=w.iap.note.text()),
                jlink=dict(source="preview", **{("hss" if page.hss else "rtt"):page.demo for page in w.waves}),
                task_trace=w.task_window.summary() if getattr(w,"task_window",None) else None,
                motor_test="reserved", link_error=w.link_error,
                bench=bench_snapshot(w.simulation,w.bench_sample if live else None,now=now))


class SessionBridge(QLocalServer):
    def __init__(self, window):
        super().__init__(window)
        self.setSocketOptions(QLocalServer.UserAccessOption)
        from .simulation_control import SessionRequests
        window.session_requests = SessionRequests(window)
        self.newConnection.connect(self.send_snapshot)
        if not self.listen(f"C3MotorUI-{os.getpid()}"):
            import warnings
            warnings.warn(self.errorString())

    def send_snapshot(self):
        while self.hasPendingConnections():
            conn=self.nextPendingConnection()
            conn.disconnected.connect(conn.deleteLater)
            conn.write(json.dumps(snapshot(self.parent()),allow_nan=False).encode()+b"\n")
            conn.disconnectFromServer()
