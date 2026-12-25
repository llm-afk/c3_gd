"""Two-image batch programming via J-Link, independent of CAN."""
import csv
import hashlib
import os
import threading
from datetime import datetime
from pathlib import Path

from PySide6 import QtWidgets as W
from PySide6.QtCore import QThread, Signal, Qt, QSettings

from app import gd_flash as gd

ROOT = Path(__file__).resolve().parents[2]
FW = ROOT.parents[1]/'2.Firmware'
LOG = ROOT/'烧录记录'


class BatchWorker(QThread):
    message = Signal(str)
    result = Signal(str,str,str,str)

    def __init__(self, images, parent):
        super().__init__(parent)
        self.images = images
        self.stop = threading.Event()

    def run(self):
        try:
            folder = LOG/datetime.now().strftime('%Y%m%d_%H%M%S_%f')
            folder.mkdir(parents=True)
            with (folder/'记录.csv').open('x',encoding='utf-8-sig',newline='') as f:
                writer = csv.writer(f)
                hashes = [hashlib.sha256(data).hexdigest() for _,_,data in self.images]
                writer.writerow(['时间','探针','UID','结果','详情','Boot SHA256','App SHA256'])
                def record(sn,uid,state,detail):
                    stamp = datetime.now().isoformat(timespec='seconds')
                    writer.writerow([stamp,sn,uid,state,detail,*hashes])
                    f.flush()
                    self.result.emit(stamp[-8:],uid,state,detail)
                gd.monitor(self.images,self.stop,self.message.emit,record,folder)
        except Exception as exc:
            self.message.emit('异常停止  ·  '+str(exc))


class FlashPanel(W.QScrollArea):
    running = Signal(bool)

    def __init__(self, available):
        super().__init__()
        self.available = available
        self.job = None
        self.settings = QSettings('C3','MotorFlash')
        self.setWidgetResizable(True)
        self.setFrameShape(W.QFrame.NoFrame)
        card = W.QFrame()
        card.setObjectName('panel')
        self.setWidget(card)
        box = W.QVBoxLayout(card)
        box.setContentsMargins(22,18,22,18)
        box.setSpacing(13)
        top = W.QHBoxLayout()
        title = W.QLabel('批量烧录   /   GD32C103CB')
        title.setStyleSheet('font-size:18px;font-weight:600')
        top.addWidget(title)
        top.addStretch()
        self.can_off = W.QPushButton('断开 CAN')
        top.addWidget(self.can_off)
        logs = W.QPushButton('打开记录')
        logs.clicked.connect(self.logs)
        top.addWidget(logs)
        box.addLayout(top)
        self.fields = []
        self.paths = W.QWidget()
        form = W.QGridLayout(self.paths)
        form.setContentsMargins(0,0,0,0)
        for i,(key,path) in enumerate([('Boot','c3_boot/build/gd/gd_boot.bin'),
                                       ('App','c3_app/build/gd_console/gd_console.bin')]):
            field = W.QLineEdit(str(self.settings.value(key,str(FW/path))))
            field.setPlaceholderText('选择 '+key+' .bin')
            field.setCursorPosition(len(field.text()))
            choose = W.QPushButton('选择文件')
            choose.clicked.connect(lambda _, edit=field:self.pick(edit))
            form.addWidget(W.QLabel(f'{key}    0x{[gd.BOOT,gd.APP][i]:08X}'),i,0)
            form.addWidget(field,i,1)
            form.addWidget(choose,i,2)
            self.fields.append(field)
        box.addWidget(self.paths)
        note = W.QLabel('SWD  ·  压下自动备份并烧录 Boot + App，显示成功后抬起。再次压下可重复烧录同一块板。')
        note.setWordWrap(True)
        note.setStyleSheet('color:#9fb4c8')
        box.addWidget(note)
        self.status = W.QLabel()
        self.status.setWordWrap(True)
        self.status.setTextFormat(Qt.PlainText)
        self.show_status('空板可直接用 J-Link 烧录 Boot + App，无需 CAN 应答')
        box.addWidget(self.status)
        row = W.QHBoxLayout()
        self.count = W.QLabel('成功  0      失败  0')
        row.addWidget(self.count)
        row.addStretch()
        self.start = W.QPushButton('开始批量烧录')
        self.start.clicked.connect(self.toggle)
        self.start.setStyleSheet('background:#007f78;color:white;padding:9px 18px;border-radius:5px')
        row.addWidget(self.start)
        box.addLayout(row)
        self.table = W.QTreeWidget()
        self.table.setHeaderLabels(['时间','UID','结果','详情'])
        self.table.setRootIsDecorated(False)
        self.table.setColumnWidth(1,255)
        self.table.setMinimumHeight(100)
        self.table.setStyleSheet('QTreeWidget{background:#0c1219;color:#dbe8f3;border:0} QHeaderView::section{background:#1e2b38;color:#9fb4c8;padding:6px;border:0}')
        box.addWidget(self.table,1)

    def logs(self):
        LOG.mkdir(exist_ok=True)
        os.startfile(str(LOG))

    def pick(self, field):
        filename,_ = W.QFileDialog.getOpenFileName(self,'选择固件',field.text(),'固件 (*.bin)')
        if filename:
            field.setText(filename)

    def show_status(self,msg):
        color = '#ff967b' if msg.startswith(('失败','异常')) else '#66e1d4'
        self.status.setStyleSheet(f'background:#13252f;color:{color};padding:14px;font-weight:600;font-size:17px')
        self.status.setText(msg)

    def hideEvent(self,event):
        if self.job and self.start.isEnabled() and not self.window().isMinimized():
            self.toggle()
        super().hideEvent(event)

    def result(self, stamp, uid, state, detail):
        if state=='开始':
            self.table.insertTopLevelItem(0,W.QTreeWidgetItem([stamp,uid,'烧录中','']))
        else:
            item = self.table.topLevelItem(0)
            item.setText(2,state)
            item.setText(3,detail)
            item.setToolTip(3,detail)
            self.ok += state=='成功'
            self.bad += state=='失败'
            self.count.setText(f'成功  {self.ok}      失败  {self.bad}')
        self.table.scrollToTop()

    def toggle(self):
        if self.job:
            self.job.stop.set()
            self.start.setEnabled(False)
            self.start.setText('等待当前操作结束')
            return
        if not self.available():
            self.show_status('请先断开 CAN 并结束其他调试任务')
            return
        paths = [Path(field.text().strip().strip('"')) for field in self.fields]
        try:
            images = gd.images(*paths)
        except Exception as exc:
            self.show_status('文件检查失败  ·  '+str(exc))
            return
        info = '\n'.join(f'{name}   {p.name}   {len(data)} B   SHA256 {hashlib.sha256(data).hexdigest()[:12]}'
                         for (name,_,data),p in zip(images,paths))
        if W.QMessageBox.question(self,'开始批量烧录',info+'\n\n当前及后续接入的同型号板将自动写入两份固件。\n请确认已失能、供电稳定、无其他控制端。校验后复位暂停。\n是否开始？',
                                   W.QMessageBox.Yes|W.QMessageBox.No,W.QMessageBox.No)!=W.QMessageBox.Yes:
            return
        if not self.available():
            return
        for (name,_,_),p in zip(images,paths):
            self.settings.setValue(name,str(p))
        self.table.clear()
        self.ok = self.bad = 0
        self.count.setText('成功  0      失败  0')
        self.paths.setEnabled(False)
        self.start.setText('停止批量烧录')
        self.show_status('正在查找 J-Link')
        self.job = BatchWorker(images,self)
        self.job.message.connect(self.show_status)
        self.job.result.connect(self.result)
        self.job.finished.connect(self.finished)
        self.running.emit(True)
        self.job.start()

    def finished(self):
        self.running.emit(False)
        self.job.deleteLater()
        self.job = None
        self.paths.setEnabled(True)
        self.start.setText('开始批量烧录')
        self.start.setEnabled(True)
        if not self.status.text().startswith('异常'):
            self.show_status('已停止  ·  可移开探针')
