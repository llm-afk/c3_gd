import multiprocessing as mp
import datetime, sys, os, queue, threading
from pathlib import Path
import numpy as np
from PySide6 import QtCore as C, QtWidgets as W, QtGui as G
import pyqtgraph as pg
from transport import ROOT,run
from trace_data import Recording,envelope

COL=['#35dac6','#ffac53','#bc9aff','#55baff','#f7d467','#ef819c','#73e590','#fe9655','#66c9fc']
NAMES=['编码器 A','编码器 B','编码器 C','A 相电流','B 相电流','C 相电流','母线电压','电机 NTC','驱动板 NTC']
UNITS=['°']*3+[' A']*3+[' V',' °C',' °C']
GROUPS=[range(3),range(3,6),range(6,7),range(7,9)]
CSS="""
QWidget{background:#0b131e;color:#c3d6e6;font:10pt 'Microsoft YaHei UI'}
QPushButton,QComboBox{background:#192b3e;border:1px solid #2b4156;border-radius:5px;padding:7px 13px}
QPushButton:hover,QComboBox:hover{background:#243c54}
QPushButton:disabled{color:#52697e}
QPushButton#connect{background:#36d2bf;color:#06272c;font-weight:bold}
QPushButton#connect:disabled{background:#284343;color:#7faaa8}
QPushButton:checked{color:#ffca6f;border-color:#e3a043}
QCheckBox{spacing:7px} QCheckBox::indicator{width:13px;height:13px}
QCheckBox::indicator:unchecked{border:1px solid #4b6279;border-radius:3px}
QToolTip{color:white;background:#1b3044}
"""
def button(label,fn):
    w=W.QPushButton(label);w.clicked.connect(fn);return w

class Scope(W.QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle('C3 GD    /    九路示波器')
        self.resize(1410,910);self.setMinimumSize(935,620)
        self.proc=None;self.closing=False;self.rec=None;self.frozen=None;self.seen=0
        self.path=ROOT;self.exporting=False;self.err='';self.uid=''
        panel=W.QWidget();self.setCentralWidget(panel)
        lay=W.QVBoxLayout(panel);lay.setContentsMargins(16,12,16,10)
        head=W.QHBoxLayout();lay.addLayout(head)
        title=W.QLabel('C3  /  九路示波器');title.setStyleSheet('color:#ecf5fc;font-size:17pt;font-weight:700')
        head.addWidget(title);head.addStretch()
        self.adc=button('NTC 原码',self.home);self.adc.setCheckable(True)
        self.span=W.QComboBox()
        for ms in [5,10,20,50,100,200,500,1000,2000,5000,10000,30000]:
            self.span.addItem(f'{ms} ms' if ms<1000 else f'{ms//1000} s',ms/1000)
        self.span.setCurrentIndex(8);self.span.currentIndexChanged.connect(self.home)
        self.pause=button('暂停显示',self.freeze);self.pause.setCheckable(True)
        self.csv=button('导出 CSV',self.save)
        self.go=button('连接',self.connect_board);self.go.setObjectName('connect')
        for w in [W.QLabel('时间窗'),self.span,self.adc,self.pause,button('复位视图',self.home),self.csv,button('记录',self.folder),self.go]:
            head.addWidget(w)
        self.state=W.QLabel('未连接    /    连接后自动备份并装入失能采集固件')
        self.state.setStyleSheet('color:#54dcce;background:#112834;padding:7px')
        lay.addWidget(self.state)
        mid=W.QHBoxLayout();lay.addLayout(mid,1)
        self.plots=[];self.lines=[];self.checks=[];self.values=[];self.bounds=[];self.cursors=[]
        self.grid=pg.GraphicsLayoutWidget();self.grid.setBackground('#0b131e')
        mid.addWidget(self.grid,1)
        side=W.QVBoxLayout();mid.addLayout(side)
        label=W.QLabel('通道     /     实时值');label.setFixedWidth(186);side.addWidget(label)
        for g,ids in enumerate(GROUPS):
            plot=self.grid.addPlot(row=g,col=0)
            plot.hideButtons();plot.setMenuEnabled(False)
            plot.showGrid(x=True,y=True,alpha=.22)
            plot.getAxis('left').setWidth(85)
            for d in ('left','bottom'):
                plot.getAxis(d).setTextPen('#9db1c7')
                plot.getAxis(d).setPen('#475f76')
                plot.getAxis(d).enableAutoSIPrefix(False)
            plot.setLabel('left',['角度 (°)','电流 (A)','母线 (V)','温度 (°C)'][g],color='#9db1c7')
            plot.setMouseEnabled(x=False,y=True)
            plot.setYRange(*[(0,360),(-1,1),(20,40),(20,40)][g],padding=0)
            if g:plot.setXLink(self.plots[0])
            if g<3:plot.getAxis('bottom').setStyle(showValues=False)
            else:plot.setLabel('bottom','采集时间 (s)',color='#92aabe')
            self.plots.append(plot)
            line=pg.InfiniteLine(angle=90,movable=False,pen=pg.mkPen('#8196ab',style=C.Qt.DashLine))
            plot.addItem(line,ignoreBounds=True);line.hide();self.cursors.append(line)
            for i in ids:
                curve=plot.plot(pen=pg.mkPen(COL[i],width=1),connect='finite',antialias=False)
                self.lines.append(curve)
                box=W.QCheckBox(NAMES[i]);box.setChecked(True)
                box.setStyleSheet('QCheckBox{color:'+COL[i]+'}QCheckBox::indicator:checked{background:'+COL[i]+';border-radius:3px}')
                box.toggled.connect(lambda yes,k=i:self.visible(k,yes))
                self.checks.append(box)
                value=W.QLabel('—');value.setStyleSheet('font:bold 13pt Consolas;color:'+COL[i])
                self.values.append(value)
                row=W.QHBoxLayout();row.addWidget(box);row.addStretch();row.addWidget(value);side.addLayout(row)
                rng=W.QLabel('窗口范围   —');rng.setStyleSheet('color:#889db4;font-size:9pt')
                side.addWidget(rng);self.bounds.append(rng);side.addStretch()
        self.grid.scene().sigMouseMoved.connect(self.cursor)
        self.plots[0].sigXRangeChanged.connect(self.zoom)
        self.info=W.QLabel();lay.addWidget(self.info)
        self.hint=W.QLabel('J-Link  15 MHz      /      10 kHz      /      9 × Float32      ·      暂停后可滚轮缩放、拖动和查看采样点')
        self.hint.setStyleSheet('color:#8da8c1;font-size:9pt');lay.addWidget(self.hint)
        self.timer=C.QTimer(self);self.timer.timeout.connect(self.tick);self.timer.start(50)
        self.events=queue.Queue();self.home()
    def visible(self,k,yes):
        self.lines[k].setVisible(yes)
        for g,ids in enumerate(GROUPS):
            self.plots[g].setVisible(any(self.checks[i].isChecked() for i in ids))
        if not any(x.isChecked() for x in self.checks):self.checks[k].setChecked(True)
        self.draw()
    def folder(self):
        self.path.mkdir(parents=True,exist_ok=True);os.startfile(self.path)
    def freeze(self,on):
        self.frozen=(self.rec.last,self.rec.n) if on and self.rec else None
        if not on:
            for line in self.cursors:line.hide()
            self.hint.setText('J-Link  15 MHz   /   10 kHz   /   9 × Float32    ·    暂停后可缩放并查看采样点')
        self.pause.setText('继续显示' if on else '暂停显示')
        for p in self.plots:p.setMouseEnabled(x=on,y=True)
        self.home()
    def home(self,*args):
        for p in self.plots[1:]:p.enableAutoRange(axis='y',enable=True)
        self.plots[0].setYRange(0,360,padding=0)
        self.draw()
    def draw(self):
        span=self.span.currentData()
        end,limit=self.frozen or ((self.rec.last,self.rec.n) if self.rec else (0,0))
        self.plots[0].setXRange(max(0,end-span),max(span,end),padding=0)
        if not limit:return
        t,Y=self.rec.window(end,span,limit)
        if self.adc.isChecked():Y[:,7:9]=Y[:,12:14]
        self.plots[3].setLabel('left','NTC (ADC)' if self.adc.isChecked() else '温度 (°C)',color='#9db1c7')
        self.display=t,Y
        self.paint_data(t,Y)
    def zoom(self,plot,limits):
        if not self.frozen or not hasattr(self,'display'):return
        t,y=self.display
        i,j=np.searchsorted(t,limits)
        if j>=i and i<len(t):self.paint_data(t[max(0,i-1):j+1],y[max(0,i-1):j+1])
    def paint_data(self,t,Y):
        for k,curve in enumerate(self.lines):
            y=Y[:,k];ok=np.isfinite(y)
            raw=k>=7 and self.adc.isChecked()
            value=f'{y[-1]:.0f}' if raw else f'{y[-1]:.2f}'+UNITS[k]
            self.values[k].setText(value if ok[-1] else '—')
            if k<3:
                bad=np.count_nonzero(Y[:,9+k]>0)
                self.checks[k].setText(NAMES[k]+(' !' if bad else ''))
                self.checks[k].setToolTip(f'当前窗口异常 {bad} 帧，CRC 或帧头异常仍显示角度')
            self.bounds[k].setText(f'{np.nanmin(y):.2f}   ～   {np.nanmax(y):.2f}' if ok.any() else '无有效数据')
            if not self.checks[k].isChecked():continue
            x,v=envelope(t,y,self.grid.width())
            curve.setData(x,v,connect='finite',symbol='o' if len(t)<250 else None,symbolSize=3,symbolBrush=COL[k],symbolPen=None)
    def cursor(self,point):
        if not self.frozen or not hasattr(self,'display'):return
        t,y=self.display
        for g,p in enumerate(self.plots):
            if p.isVisible() and p.sceneBoundingRect().contains(point):
                x=p.vb.mapSceneToView(point).x()
                j=int(np.argmin(abs(t-x)))
                for line in self.cursors:line.setValue(t[j]);line.show()
                self.hint.setText(f'{t[j]:.4f} s     '+ '     '.join(NAMES[i]+' '+(f'{y[j,i]:.3f}'+(' ADC' if i>=7 and self.adc.isChecked() else UNITS[i]) if np.isfinite(y[j,i]) else '—') for i in GROUPS[g]))
                return
    def connect_board(self):
        if self.proc:
            self.stop.set();self.go.setEnabled(False);self.state.setText('正在停止并恢复，请保持供电与连接');return
        if W.QMessageBox.question(self,'连接示波器','请确认 GD32C103CB 已失能、供电稳定、现场隔离、无其他控制端。\n将备份 128 KiB 并换刷失能固件，断开后恢复校验并复位暂停。\n若上次恢复中断，本次仅恢复原程序。',W.QMessageBox.Ok|W.QMessageBox.Cancel,W.QMessageBox.Cancel)!=W.QMessageBox.Ok:return
        self.begin()
    def begin(self,expected=None,seconds=None):
        self.path=ROOT/datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f')
        self.path.mkdir(parents=True)
        self.rec=Recording(self.path/'samples.bin');self.seen=0;self.err='';self.uid=''
        for i,line in enumerate(self.lines):
            line.clear();self.values[i].setText('—');self.bounds[i].setText('—')
        if hasattr(self,'display'):del self.display
        self.pause.setChecked(False);self.freeze(False)
        self.stop=mp.Event();self.events=mp.Queue()
        self.proc=mp.Process(target=run,args=(self.path,self.stop,self.events,expected,seconds))
        self.proc.start();self.go.setText('断开并恢复');self.state.setText('正在连接…')
    def tick(self):
        try:
            while True:
                key,msg=self.events.get_nowait()
                if key=='status':
                    self.state.setText(msg)
                    if msg.startswith('已识别'):self.uid=msg.split()[-1][:8]
                if key=='error':self.err=msg
                if key=='csv':
                    self.exporting=False;self.state.setText(msg)
        except queue.Empty:pass
        if self.rec and (self.proc or not self.seen):
            try:
                self.rec.refresh()
                if self.rec.n!=self.seen and not self.frozen:self.draw()
                self.seen=self.rec.n
                self.info.setText(f'{self.uid}     ·     10 kHz     /     15 MHz      |      {self.rec.n:,} 帧      ·      丢帧 {self.rec.lost:,}      ·      {self.rec.last:.3f} s')
            except Exception as e:
                self.err=str(e)
                if self.proc:self.stop.set()
        if self.proc and not self.proc.is_alive():
            self.proc.join()
            if self.proc.exitcode:self.err='采集进程异常退出，请重新连接核对恢复'
            self.proc=None;self.go.setText('连接');self.go.setEnabled(True)
            if self.err:
                pending=list(ROOT.glob('*/restore.required'))
                note='  ·  有未完成的恢复任务，请重新连接原板' if any(not (x.parent/'restored.ok').exists() for x in pending) else ''
                self.state.setText(self.err+note)
            if self.closing:self.close()
        self.pause.setEnabled(bool(self.seen))
        self.csv.setEnabled(bool(self.seen) and not self.exporting and not self.proc)
        if not self.proc:self.go.setEnabled(not self.exporting)
    def save(self):
        path=self.path/('scope_'+datetime.datetime.now().strftime('%H%M%S_%f')+'.csv')
        self.exporting=True;self.state.setText('正在导出完整记录…')
        def export():
            try:self.rec.export(path);msg='已保存 '+path.name
            except Exception as e:msg=str(e)
            self.events.put(('csv',msg))
        threading.Thread(target=export).start()
    def closeEvent(self,e):
        if self.proc:
            self.closing=True;self.stop.set();e.ignore();self.go.setEnabled(False)
            self.state.setText('正在恢复原程序，校验完成后退出')
        else:e.accept()

if __name__=='__main__':
    mp.freeze_support()
    app=W.QApplication(sys.argv);app.setStyleSheet(CSS)
    window=Scope();window.showMaximized()
    sys.exit(app.exec())

