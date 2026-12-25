"""Non-modal, read-only view of a single driver task."""
import csv
from datetime import datetime
from pathlib import Path

from PySide6 import QtWidgets as W
from PySide6.QtCore import Qt, QTimer, QRectF, QPointF
from PySide6.QtGui import QColor, QPainter, QPen, QPolygonF
from app.communication import sdo
from app.communication.drive_status import CALIBRATE, NAMES

PHASES = (("升流","定角对齐","正转采集","减速与换向","反转采集与双向验证","减速与降流"),
          ("对齐","相电阻","d 轴电感","q 轴电感","加速","滑行测磁链","制动"))
ERRORS = (("", "参数异常","编码器反馈无效","行程异常","回零偏差过大","拟合失败","校准通信超时","快环采样停机","母线过压","母线欠压"),
          ("","参数异常","反馈无效","转动异常","相电阻异常","Ld 异常","Lq 异常",
           "转速不足","磁链异常","制动异常"))
COLORS = ("#75dbcf","#ffa477","#91b4ff")


class Plot(W.QWidget):
    def __init__(self, title, names, count, unit):
        super().__init__()
        self.title, self.names, self.count, self.unit = title, names, count, unit
        self.series = [[] for _ in names]
        self.times = []
        self.sample_ms = .5
        self.setMinimumHeight(136)

    def add_current(self, seconds, dq):
        self.times.append(seconds)
        for line, value in zip(self.series, dq):
            line.append(value)
        self.update()

    def x_value(self, i):
        if self.times:
            return self.times[i]
        if not self.count:
            return (i+1)*self.sample_ms
        return i*360/self.count

    def paintEvent(self,event):
        p = QPainter(self)
        p.setPen(QColor("#2b3948"))
        p.setBrush(QColor("#111820"))
        p.drawRoundedRect(QRectF(self.rect()).adjusted(.5,.5,-.5,-.5),7,7)
        p.setPen(QColor("#e5edf7"))
        p.drawText(14,23,self.title)
        cursor = self.width()-14
        for j in range(len(self.names)-1,-1,-1):
            name = self.names[j]
            text_width = p.fontMetrics().horizontalAdvance(name)
            cursor -= text_width
            p.setPen(QColor("#e5edf7"))
            p.drawText(cursor,23,name)
            cursor -= 8
            p.setPen(QPen(QColor(COLORS[j]),1.5))
            p.drawLine(cursor-14,18,cursor,18)
            cursor -= 14+14
        x,y,w,h = 64,41,self.width()-94,self.height()-69
        size = len(self.series[0])
        if self.count:
            right = 360
        elif self.unit == " s":
            right = 2
            while self.times and right < self.times[-1]:
                right *= 2
        else:
            right = max(500, ((int(size*self.sample_ms+99.5))//100)*100)
        limit = max(.01,max((abs(v) for line in self.series for v in line),default=1)*1.1)
        for k in range(5):
            xx,yy = x+w*k/4,y+h*k/4
            p.setPen(QColor("#22303e"))
            p.drawLine(QPointF(xx,y),QPointF(xx,y+h))
            if k==2:
                p.setPen(QColor("#354a5c"))
            p.drawLine(QPointF(x,yy),QPointF(x+w,yy))
            p.setPen(QColor("#99aec4"))
            if k%2==0 or h>130:
                p.drawText(QRectF(1,yy-10,x-8,20),Qt.AlignRight|Qt.AlignVCenter,f"{limit*(2-k)/2:.3g}")
            val = right*k/4
            p.drawText(QRectF(xx-32,y+h+3,64,20),Qt.AlignCenter,f"{val:g}{self.unit}")
        p.setRenderHint(QPainter.Antialiasing)
        p.setBrush(Qt.NoBrush)
        for j,line in enumerate(self.series):
            p.setPen(QPen(QColor(COLORS[j]),1.12))
            x_scale = w/right
            poly = QPolygonF([QPointF(x+self.x_value(i)*x_scale,y+h*.5*(1-v/limit))
                              for i,v in enumerate(line)])
            if line:
                p.drawPolyline(poly)
        p.end()


class TaskWindow(W.QDialog):
    def __init__(self,parent,code):
        super().__init__(parent,Qt.Window)
        self.code = code
        self.node = parent.parameters.node
        self.kind = 1 if code==CALIBRATE else 2
        self.waiting = True
        self.ended = False
        self.pages = 0
        self.result = None
        self.stages = []
        self.setWindowTitle(f"{NAMES[code]}  ·  ID {self.node}")
        self.finished.connect(self.done_dialog)
        self.setMinimumWidth(515)
        self.resize(740,660 if self.kind==1 else 400)
        self.setStyleSheet("QDialog{background:#0a0e13;} QLabel{color:#b0c3d8;font-size:13px;}")
        layout = W.QVBoxLayout(self)
        layout.setContentsMargins(14,14,14,14)
        layout.setSpacing(10)
        bar = W.QHBoxLayout()
        self.status = W.QLabel("等待驱动器应答")
        self.status.setStyleSheet("color:#8ce0d7;font-size:16px;font-weight:600")
        self.count = W.QLabel()
        self.phase_number = W.QLabel()
        self.phase_number.setStyleSheet("color:#9eb2c8;font-size:14px")
        bar.addWidget(self.status)
        bar.addSpacing(3)
        bar.addWidget(self.phase_number)
        bar.addStretch()
        self.current = W.QLabel()
        self.current.setStyleSheet("color:#e0e9f4;font-size:13px")
        self.current.setMinimumWidth(self.current.fontMetrics().horizontalAdvance("Id -100.00 A  Iq -100.00 A"))
        bar.addWidget(self.current)
        bar.addStretch()
        bar.addWidget(self.count)
        layout.addLayout(bar)
        if self.kind==1:
            self.dq_plot = Plot("实测电流  ·  A",("Id","Iq"),0," s")
            layout.addWidget(self.dq_plot,1)
            self.plot = Plot("扫描误差  ·  机械角 °",
                             ("正扫误差表","反扫误差表","融合误差表"),128,"°")
            self.table = Plot("等效误差  ·  机械角 °",("等效误差",),256,"°")
            layout.addWidget(self.plot,1)
            layout.addWidget(self.table,1)
            self.extra = W.QLabel()
        else:
            self.plot = Plot("实测电流  ·  A",("Id","Iq"),0," ms")
            layout.addWidget(self.plot,1)
            self.extra = W.QLabel()
            self.extra.setWordWrap(True)
            self.values([0]*4)
        footer = W.QHBoxLayout()
        footer.addWidget(self.extra,1)
        self.export = W.QPushButton("导出 CSV")
        self.export.setEnabled(False)
        self.export.setStyleSheet("QPushButton{color:#a1e6e1;background:#1b3037;border:1px solid #376266;"
                                  "border-radius:5px;padding:6px 14px} QPushButton:hover{background:#24404b}"
                                  "QPushButton:disabled{background:#151c24;color:#748599;border-color:#293744}")
        self.export.clicked.connect(self.export_csv)
        if self.kind == 2:
            self.requests = []
            self.identified = ()
            self.same_session = True
            self.write = W.QPushButton("写入参数")
            self.write.setStyleSheet(self.export.styleSheet())
            self.write.setEnabled(False)
            self.write.clicked.connect(self.write_results)
            self.settle = QTimer(self)
            self.settle.setSingleShot(True)
            self.settle.timeout.connect(self.enable_write)
            parent.parameters.session_changed.connect(self.invalidate)
            parent.parameters.write_done.connect(self.written)
            footer.addWidget(self.write)
        footer.addWidget(self.export)
        layout.addLayout(footer)

    def enable_write(self):
        self.write.setEnabled(self.same_session and len(self.identified)==4
                              and all(v>0 for v in self.identified))

    def invalidate(self):
        self.settle.stop()
        self.same_session = False
        self.requests.clear()
        self.write.setEnabled(False)

    def write_results(self):
        panel = self.parent().parameters
        if not self.same_session or self.requests or not self.result:
            return
        if not panel.ready() or panel.node != self.node:
            self.status.setText("通信忙或节点已切换")
            return
        # Use the original SI floats, never parse the rounded display strings.
        self.requests = [sdo.write_request(i, v) for i,v in
                         zip((0x2300,0x2301,0x2302,0x2303), self.identified)]
        self.write.setEnabled(False)
        self.send_next()

    def send_next(self):
        panel = self.parent().parameters
        panel.submit(self.requests[0])
        if panel.pending != self.requests[0]:
            self.written(self.requests[0], False)
        else:
            self.status.setText(f"写入中  {5-len(self.requests)}/4")

    def written(self, request, accepted):
        if not self.requests or request != self.requests[0]:
            return
        if not accepted:
            self.status.setText(f"已写入 {4-len(self.requests)}/4，0x{sdo.index_of(request):04X} 未确认")
            self.requests.clear()
        else:
            self.requests.pop(0)
            if self.requests:
                self.send_next()
                return
            self.status.setText("已写入 4/4")
        self.write.setEnabled(self.same_session)

    def csv_rows(self):
        if self.kind == 1:
            yield ("曲线", "采样序号", "行程角度(°)", "机械角误差或补偿(°)")
            for chart, names in ((self.plot, ("建表前","验证")), (self.table, ("补偿",))):
                for name, series in zip(names, chart.series):
                    for i, value in enumerate(series):
                        yield (name, i+1, chart.x_value(i), value)
        else:
            yield ("时间(ms)", "Id(A)", "Iq(A)")
            for i, (d, q) in enumerate(zip(*self.plot.series)):
                yield (self.plot.x_value(i), d, q)

    def export_csv(self):
        rows = list(self.csv_rows())
        name = f"{NAMES[self.code]}_ID{self.node}_{datetime.now():%Y%m%d_%H%M%S}.csv"
        dialog = W.QFileDialog(self, "导出 CSV", name, "CSV (*.csv)")
        dialog.setAcceptMode(W.QFileDialog.AcceptSave)
        dialog.setDefaultSuffix("csv")
        dialog.setAttribute(Qt.WA_DeleteOnClose)
        dialog.fileSelected.connect(lambda path: self.save_csv(path, rows))
        dialog.open()

    def save_csv(self, path, rows):
        try:
            with Path(path).open("w", newline="", encoding="utf-8-sig") as stream:
                csv.writer(stream).writerows(rows)
        except OSError as exc:
            W.QMessageBox.warning(self, "导出失败", str(exc))

    def values(self,results):
        self.extra.setText("      ".join(name+"  "+(f"{v*scale:.4g} {unit}" if v>0 else "—")
            for name,v,scale,unit in zip(("Rs","Ld","Lq","磁链"),results,(1e3,1e6,1e6,1e3),("mΩ","µH","µH","mWb"))))

    def acknowledge(self,message):
        self.waiting = False
        if message != NAMES[self.code]+"请求已受理":
            self.finish(message,False)
        else:
            self.status.setText("等待过程数据")

    def finish(self,text,ok):
        self.ended = True
        self.result = ok
        if self.stages:
            self.phase_number.setText(f"{self.phase_number.text()}  {self.stages[-1]}")
        self.current.clear()
        self.current.hide()
        self.status.setText(text)
        if not ok:
            self.status.setStyleSheet("color:#ffac9d;font-size:15px")

    def summary(self):
        return dict(kind=self.kind, status=self.status.text(), success=self.result,
                    stages=self.stages, pages=self.pages,
                    samples=[len(s) for s in self.plot.series]+([len(self.table.series[0])] if self.kind==1 else []),
                    detail=self.extra.text())

    def consume(self,ticket,page):
        if ticket!=self.code or self.ended or self.waiting:
            return
        if "message" in page:
            self.finish(page["message"],False)
            return
        phases = PHASES[self.kind-1]
        if self.kind==2:
            self.plot.sample_ms=page.get("sample_ms",.5)
            if self.plot.sample_ms==4:
                phases=("对齐","相电阻","电感辨识","加速","正向测磁链","换向","反向测磁链与减速")
        stage = phases[page["stage"]]
        self.phase_number.setText(f"{page['stage']+1}/{len(phases)}")
        if stage not in self.stages:
            self.stages.append(stage)
        self.status.setText(stage)
        dq = page.get("dq")
        self.current.setText(f"Id {dq[0]:.2f} A  Iq {dq[1]:.2f} A" if dq and page["op"] == 1 else "")
        pts = page["points"]
        self.pages += 1
        if self.kind==1:
            if dq and page["op"] == 1 and "elapsed_s" in page:
                self.dq_plot.add_current(page["elapsed_s"], dq)
            for i,v in enumerate(pts,page["start"]):
                if i<384:
                    self.plot.series[i//128].append(v*360/(65536*64))
                elif i<640:
                    self.table.series[0].append(v*360/(65536*64))
            a,b,c,d = self.summary()["samples"]
            self.count.setText(f"正扫  {a}/128     反扫  {b}/128     融合  {c}/128     等效  {d}/256")
            if pts:
                self.table.update()
        else:
            for j,line in enumerate(self.plot.series):
                line.extend(v*.01 for v in pts[j::2])
            rate="250 Hz" if self.plot.sample_ms==4 else "2 kHz"
            self.count.setText(f"{len(self.plot.series[0])*self.plot.sample_ms:g} ms    ·    {rate}")
            self.values(page["results"])
        if pts:
            self.export.setEnabled(True)
            self.plot.update()
        if page["finished"]:
            op,err = page["op"],page["error"]
            text = ("","执行中","已完成","执行失败","请求被拒绝","已中断")[op]
            reasons = ERRORS[self.kind-1]
            if err:
                text += " · "+(reasons[err] if err<len(reasons) else str(err))
            self.finish(text,op==2)
            if self.kind == 2 and self.result and self.same_session:
                self.identified = tuple(page["results"])
                # The final task page can precede the idle/bridge-off acknowledgement.
                self.settle.start(20)

    def done_dialog(self):
        if self.kind == 2:
            self.invalidate()
        if self.parent().task_window is self:
            self.parent().task_window = None
        self.deleteLater()
