"""Qt UI and wire regression. Never opens USB."""
import os
import multiprocessing as mp
import numpy as np
from collections import deque

from math import sin
from time import perf_counter, sleep
from struct import pack
from PySide6.QtTest import QTest
from PySide6.QtCore import Qt
from PySide6.QtGui import QFontDatabase, QFont
from app.can_driver import Frame
from app.ui import window
from app.communication.link import TIMINGS, detect, Link, discover, feedback, target_bytes


class Loop:
    def __init__(self, nodes=(17,)):
        self.nodes = nodes
        self.moving = mp.Value("i",0)
        self.log = mp.Queue()
        self.latched = mp.Value("I",0)
        self.completed = mp.Value("I",0)
        self.replies = deque()

    def send(self, f):
        assert f.is_fd and f.brs and not f.is_extended
        if f.data == bytes.fromhex("40 17 21 00 00 00 00 00"):
            node = f.can_id - 0x600
            assert 1 <= node <= 127
            if node in self.nodes:
                self.replies.append(Frame(0x580+node,bytes.fromhex("43 17 21 00 00 00 00 00"),is_fd=True,brs=True))
            return
        if f.can_id == 0x611 and f.data[0]==0x40:
            raise AssertionError("unexpected background SDO query")
        if f.can_id==0x411:
            assert f.data in (bytes([2,1,0,0]),bytes([2,2,0,0]))
            self.replies.append(Frame(0x391,f.data+pack("<4BIHBB",2 if self.completed.value==f.data[1] else 1,1,0,0,2,0,0,5)+bytes(48)))
            return
        if f.can_id in (0x311,0x32a):
            node=f.can_id-0x300
            status=bytearray(32)
            status[2]=1
            status[4]=2 if self.moving.value==node else 1
            status[7]=int(status[4]==2)
            self.replies.append(Frame(0x280+node,bytes(status),is_fd=True,brs=True))
            return
        packet=(f.can_id,f.data)
        if packet != getattr(self,"last",None):
            self.log.put(packet)
            self.last=packet
        if f.can_id == 0x12a:
            self.replies.append(Frame(0x1ba,pack("<fffhhI",42.,0.,0.,220,240,0),is_fd=True,brs=True))
        elif f.can_id == 0x111:
            assert len(f.data) == 16
            self.replies.append(Frame(0x1a1,pack("<fffhh", .15, 0., .5, 253, 307)+pack("<I",self.latched.value),is_fd=True,brs=True))
        else:
            assert f.can_id==0x611 and f.data[4] in (1,2,3,241,242,255)
            self.replies.append(Frame(0x591,pack("<BHBI",0x80 if self.latched.value and f.data[4]==1 else 0x60,0x2002,0,0),is_fd=True,brs=True))

    def recv(self,timeout):
        assert timeout==0
        return self.replies.popleft() if self.replies else None

    def __call__(self, **kwargs):
        assert kwargs == dict(bitrate=1000000, data_bitrate=4000000, sample_point=.85,
                              data_sample_point=.80, one_shot=True)
        return self

    def close(self):
        pass


if __name__=="__main__":
    app = window.W.QApplication([])
    for name in ["msyh.ttc","msyhbd.ttc","consola.ttf","consolab.ttf"]:
        QFontDatabase.addApplicationFont("C:/Windows/Fonts/"+name)
    app.setFont(QFont("Microsoft YaHei UI", 10))
    for nodes in ((), (127,), (2, 45)):
        assert discover(Loop(nodes),mp.Event()) == list(nodes)
    tried = []
    def alternate(**kwargs):
        timing = tuple(kwargs[k] for k in ("bitrate","data_bitrate","sample_point","data_sample_point"))
        tried.append(timing)
        return Loop((51,) if timing==TIMINGS[2] else ())
    probe, nodes, timing = detect(alternate,mp.Event())
    assert nodes == [51] and timing == TIMINGS[2] and tried == list(TIMINGS[:3])
    probe.close()
    tried.clear()
    probe, nodes, timing = detect(alternate, mp.Event(), recovery=(1, TIMINGS[5]))
    assert nodes == [51] and tried == [TIMINGS[5], *TIMINGS[:3]]
    probe.close()
    # Read-only startup probe, then PDO and explicit commands only.
    loop = Loop()
    window.Link=lambda target, **kwargs: Link(target,loop,node=None)
    win=window.Window()
    assert win.windowTitle()=="电机测试软件" and not win.windowIcon().isNull()
    assert win.values() == (0, 0, 0, 0, 0)
    for field, slider, lo, hi in zip(win.fields, win.sliders,
                                     (-100, -100, -100, 0, 0), (100, 100, 100, 100, 10)):
        scale = 10**field.decimals()
        assert (field.minimum(), field.maximum()) == (lo, hi)
        assert (slider.minimum(), slider.maximum()) == (lo*scale, hi*scale)
    win.show()

    def check_bounds():
        QTest.qWait(150)
        assert min(p.width() for p in win.plots)>400
        assert len({p.width() for p in win.plots})==1
        assert min(p.height() for p in win.plots)>=140

    def until(ok):
        start=perf_counter()
        while not ok():
            QTest.qWait(10)
            sleep(.005)
            assert perf_counter()-start<8,win.detail
    assert feedback(bytes(16)+bytes.fromhex("00 42 00 00"))[-1]==0x4200
    assert feedback(bytes(18)) is None
    for f,x in zip(win.fields,(.15,-.2,.5,12,1.25)):
        f.setValue(x)
    check_bounds()
    until(lambda: win.online and win.last and not win.busy)
    assert loop.log.get(timeout=1)==(0x111,pack("<fffHH",.15,-.2,.5,1200,125))
    assert win.temps[0].text()=="25.3 °C"
    assert win.faults.parentWidget() is win.temps[1].parentWidget()
    assert feedback(bytes(16))[-1]==-1
    assert feedback(bytes(20))[-1]==0
    assert feedback(bytes(16)+pack("<I",0x41000))[-1]==0x41000
    loop.latched.value=4096
    until(lambda: win.faults.items == ("12   编码器未校准",))
    loop.latched.value=0
    until(win.faults.isHidden)
    win.sliders[0].setValue(-321)
    assert win.fields[0].value()==-.321
    assert loop.log.get(timeout=1)==(0x111,pack("<fffHH",-.321,-.2,.5,1200,125))
    for i, raw in enumerate((100, 200, -300, 1500, 120)):
        win.sliders[i].setValue(raw)
        assert loop.log.get(timeout=1)==(0x111,target_bytes(win.values()))
    for i, hi in enumerate((100, 100, 100, 100, 10)):
        win.sliders[i].setValue(win.sliders[i].maximum())
        assert win.fields[i].value() == hi
        assert loop.log.get(timeout=1) == (0x111, target_bytes(win.values()))
    assert target_bytes(win.values()) == pack("<fffHH", 100, 100, 100, 10000, 1000)
    for i, lo in enumerate((-100, -100, -100, 0, 0)):
        win.fields[i].setValue(lo)
        assert win.sliders[i].value() == win.sliders[i].minimum()
        assert loop.log.get(timeout=1) == (0x111, target_bytes(win.values()))
    assert target_bytes(win.values()) == pack("<fffHH", -100, -100, -100, 0, 0)
    until(lambda:win.rate is not None)
    print("TX RX",win.rate)
    assert min(win.rate)>900
    win.sliders[2].setValue(100)
    assert loop.log.get(timeout=1)==(0x111,target_bytes(win.values()))
    win.toggle()
    until(lambda:win.worker is None)
    assert loop.log.empty()
    loop.nodes=(17,42)
    win.toggle()
    until(win.choice.isVisible)
    assert loop.log.empty() and all(w.isEnabled() for w in win.actions.values())
    win.select_node(1)
    until(lambda: win.online and win.last and not win.busy)
    assert loop.log.get(timeout=1)==(0x111,target_bytes(win.values()))
    session=win.worker
    for blocked in (17,42):
        loop.moving.value=blocked
        win.select_node(2)
        until(lambda:not win.switching)
        assert win.parameters.node==17 and loop.log.empty()
    loop.moving.value=0
    for index,node,position in ((2,42,42.),(1,17,.15)):
        win.select_node(index)
        until(lambda:not win.switching and win.last)
        assert win.worker is session and win.parameters.node==win.iap.node==node
        assert win.choice.currentData()==node and abs(win.values_rx[0]-position)<.001
        assert loop.log.get(timeout=1)==(0x100+node,bytes(16))
    # Force the shared slot to be busy until the command has reached the model.
    with win.worker.targets._guard:
        win.sliders[2].setValue(100)
        win.enable.click()
        until(lambda:win.detail=="使能请求已受理")
        assert loop.log.get(timeout=1)==(0x111,target_bytes(win.values()))
        addr, first_enable = loop.log.get(timeout=1)
        assert addr == 0x611 and first_enable == bytes.fromhex("2B 02 20 00 01 00 00 00")
    print("PASS latest PDO before enable under contention")
    win.activateWindow()
    QTest.qWait(60)
    QTest.keyClick(win,Qt.Key_Escape)
    until(lambda:win.detail=="失能请求已受理")
    until(lambda: win.online and win.last and not win.busy)
    win.enable.click()
    until(lambda:win.detail=="使能请求已受理")
    win.plots[1].setFocus()
    QTest.keyClick(win.plots[1], Qt.Key_Escape)
    until(lambda:win.detail=="失能请求已受理")
    log=[first_enable]
    for _ in range(12):
        n,d=loop.log.get(timeout=1)
        if n==0x611: log.append(d)
        if len(log)==4: break
    assert log==[bytes.fromhex("2B 02 20 00 01 00 00 00"),bytes.fromhex("2B 02 20 00 02 00 00 00")]*2
    from app.communication.drive_status import CLEAR, ZERO, IDENTIFY, CALIBRATE, ENABLE
    def check_command(code, reply="请求已受理"):
        assert all(w.isEnabled() for w in win.actions.values())
        win.actions[code].click()
        until(lambda: win.detail==window.NAMES[code]+reply)
        while True:
            addr,frame=loop.log.get(timeout=1)
            if addr==0x611:
                assert frame==bytes([0x2b,2,0x20,0,code,0,0,0])
                break
    for code in (ZERO,CALIBRATE,IDENTIFY):
        check_command(code)
        if code in (CALIBRATE,IDENTIFY):
            until(lambda: win.task_window.pages > 0)
            assert win.task_window.isVisible()
            win.task_window.close()
            assert win.task_window is None
            assert win.trace_mode == code
            loop.completed.value = 1 if code==CALIBRATE else 2
            until(lambda: win.trace_mode==0 and perf_counter()-win.last<.1)
    loop.latched.value=0x41000
    until(lambda: win.faults.isVisible() and win.faults.items==("12   编码器未校准","18   驱动器过温"))
    loop.latched.value=0x40000
    until(lambda: win.faults.items==("18   驱动器过温",))
    check_command(ENABLE,"请求被拒绝")
    assert "拒绝" not in win.drive_text.text()
    check_command(CLEAR)
    loop.latched.value=0
    until(win.faults.isHidden)
    from app.ui import scope, wave_render
    from unittest.mock import patch, MagicMock
    peaks=np.zeros(10000)
    peaks[23],peaks[-1]=7,-9
    plot=win.plots[-1]
    plot.yrange=(-10,10)
    area=plot.plot_rect()
    x=np.linspace(area.left(),area.right(),len(peaks))
    with patch.object(wave_render, "_polyline", wraps=wave_render._polyline) as path:
        plot.trace(MagicMock(),area,x,peaks,scope.ACTUAL)
        xx,yy=path.call_args.args
        assert np.array_equal(xx,x)
        assert np.allclose(yy,area.bottom()-(peaks+10)*area.height()/20)
    win.toggle()
    until(lambda:win.worker is None)
    assert all(w.isEnabled() for w in win.actions.values())
    for widget in win.actions.values():
        widget.click()
    assert win.worker is None and not win.busy
    rows=[]
    now=perf_counter()
    for i in range(8001):
        t=(i-8000)*.001
        rows.append((now+t, .15*sin(3*t),.45*sin(3*t+1.57),.5*sin(3*t+.7),
            .146*sin(3*t-.26),.44*sin(3*t+1.31),.47*sin(3*t+.43)+.04*sin(84*t),25.3,30.7,0))
    win.timeline.reset()
    win.push(np.array(rows))
    win.last=now
    check_bounds()
    for f,x in zip(win.fields,(.15,-.2,.5,12,1.25)):
        f.setValue(x)

    win.paint_data()
    app.processEvents()
    QTest.qWait(150)
    assert all(len(p.t)==len(p.ref)==len(p.fb)>0 for p in win.plots)
    (x0,x1),(y0,y1)=win.plots[0].xrange,win.plots[0].yrange
    assert abs(x1-x0-10)<.01
    fill=.3/(y1-y0)
    print("Y fill",fill)
    assert .68 < fill < .72
    if os.environ.get("MIT_PREVIEW"):
        assert win.grab().save(os.environ["MIT_PREVIEW"])
    small=np.tile(np.asarray(rows[-3000:]),(4,1))
    small[:,1:7]*=.1
    win.push(small)
    QTest.qWait(250)
    y0,y1=win.plots[0].yrange
    assert .04 < y1-y0 < .05, y1-y0
    def linked(paused,span,left=None):
        win.paint_data()
        for plot in win.plots:
            a,b=plot.xrange
            assert plot.clock.paused==paused and abs(b-a-span)<1e-6
            if left is not None: assert abs(a-left)<1e-6
    from PySide6.QtCore import QPoint
    from PySide6.QtGui import QWheelEvent
    viewport=win.plots[1]
    pos=viewport.rect().center()
    def double_click():
        QTest.mouseDClick(viewport,Qt.LeftButton,Qt.NoModifier,pos)
        QTest.mouseRelease(viewport,Qt.LeftButton,Qt.NoModifier,pos)
        QTest.qWait(50)
    def wheel(mod=Qt.NoModifier):
        app.sendEvent(viewport,QWheelEvent(pos,viewport.mapToGlobal(pos),QPoint(),QPoint(0,120),
                                          Qt.NoButton,mod,Qt.ScrollUpdate,False))
        win.paint_data()
    wheel()
    wheel(Qt.ControlModifier)
    linked(False,10)
    assert not win.timeline.manual_y
    frozen_limits=[plot.yrange for plot in win.plots]
    frozen_images=[plot.grab().toImage() for plot in win.plots]
    double_click()
    linked(True,10)
    assert frozen_limits==[plot.yrange for plot in win.plots]
    assert frozen_images==[plot.grab().toImage() for plot in win.plots]
    wheel()
    linked(True,8)
    assert frozen_limits==[plot.yrange for plot in win.plots]
    print("PASS identical pixels and Y limits on pause for all three plots")
    lo,hi=viewport.yrange
    wheel(Qt.ControlModifier)
    linked(True,8)
    assert abs(np.ptp(viewport.yrange)/(hi-lo)-.8)<1e-6
    assert set(win.timeline.manual_y)=={1}
    end=win.timeline.end
    QTest.mousePress(viewport,Qt.LeftButton,Qt.NoModifier,pos)
    QTest.mouseMove(viewport,pos+QPoint(22,0),delay=40)
    QTest.mouseMove(viewport,pos+QPoint(52,0),delay=40)
    QTest.mouseRelease(viewport,Qt.LeftButton,Qt.NoModifier,pos+QPoint(52,0))
    assert win.timeline.end<end
    lo,hi=viewport.yrange
    end=win.timeline.end
    QTest.mousePress(viewport,Qt.LeftButton,Qt.NoModifier,pos)
    QTest.mouseMove(viewport,pos+QPoint(8,15),delay=30)
    QTest.mouseRelease(viewport,Qt.LeftButton,Qt.NoModifier,pos+QPoint(8,15))
    win.paint_data()
    assert win.timeline.end<end and viewport.yrange[0]>lo
    assert abs(np.ptp(viewport.yrange)-(hi-lo))<1e-6
    assert set(win.timeline.manual_y)=={1}
    double_click()
    linked(False,10)
    assert not win.timeline.manual_y
    win.timeline.set_range(5)
    linked(False,10)
    win.timeline.toggle_pause()
    linked(True,10)
    win.timeline.set_range(4,6)
    linked(True,4,2)
    frozen=win.timeline.visible()[1].copy()
    win.push(np.tile(small,(4,1)))
    assert np.array_equal(win.timeline.visible()[1],frozen)
    win.timeline.toggle_pause()
    linked(False,10,win.timeline.count/1000-10)
    assert len(win.timeline.visible()[1])==10000
    samples = np.arange(10000,19000)/1000
    viewport.xrange = (10.,20.)
    a = viewport.screen_x(samples,viewport.plot_rect())
    viewport.xrange = (10.021,20.021)
    b = viewport.screen_x(samples,viewport.plot_rect())
    delta = (a-b)*viewport.devicePixelRatioF()
    assert np.allclose(delta,round(delta[0]),atol=1e-7)
    assert len(np.unique(a))==len(samples)
    test_rows=np.zeros((10,6))
    for bottom,top in [(-.03,.02),(-.2,.35),(-.05,1.8)]:
        test_rows[:2,4]=(bottom,top)
        viewport.paint_samples(np.arange(10)/1000,test_rows)
        low,high=viewport.yrange
        assert low==-high and low<=bottom and high>=top
    print("PASS pixel-aligned scrolling, raw single-sample spikes")
    print("PASS linked zoom, pause, pan, resume and buffer wrap")
    win.showMinimized()
    QTest.qWait(50)
    assert not win._exposed
    win.push(small)
    assert win.timeline.dirty
    win.showNormal()
    until(lambda: win._exposed)
    linked(False,10,win.timeline.count/1000-10)
    win.timeline.toggle_pause()
    win.paint_data()
    held=[q.xrange for q in win.plots]
    win.showMinimized()
    QTest.qWait(50)
    win.push(small)
    win.showNormal()
    until(lambda: win._exposed)
    assert held==[q.xrange for q in win.plots] and win.timeline.paused
    print("PASS restore latest data and preserve paused snapshot")
    win.resize(1040,650)
    check_bounds()
    print("PASS motor plots, ID 17, multiple IDs, Qt, PDO5, temperatures, enable, Esc, disconnect")
    win.close()
