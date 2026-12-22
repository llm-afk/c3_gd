import os
os.environ['QT_QPA_PLATFORM']='offscreen'
if __name__=='__main__':
    import time,sys,subprocess,tempfile
    runtime=tempfile.TemporaryDirectory()
    os.environ["C3_TEST_SESSION"]=os.path.join(runtime.name,"session.json")
    from server import SESSION,query
    from simulator import HERE,build
    sys.path.insert(0,str(HERE.parent/'电机测试软件'))
    from app.ui.window import W,Window
    from app.can_driver.offline import OfflineBus
    if SESSION.exists(): raise SystemExit('Refusing to use an existing simulation')
    build()
    process=subprocess.Popen([sys.executable,'-B','server.py'],cwd=HERE)
    app=W.QApplication([])
    def wait(check,limit=6):
        end=time.monotonic()+limit
        while time.monotonic()<end:
            app.processEvents()
            if check(): return
            time.sleep(.012)
        raise TimeoutError('simulation timeout')
    win=None
    try:
        wait(SESSION.exists)
        assert SESSION.exists()
        win=Window(simulation=SESSION.is_file())
        win.show()
        wait(lambda:win.online)
        assert win.serial==OfflineBus.serial_number
        wait(lambda:win.rate and win.rate[1]>0)
        print('Measured virtual PDO TX/RX Hz',win.rate)
        win.fields[1].setValue(3)
        win.fields[4].setValue(4)
        win.enable.click()
        wait(lambda:query('sample')['rpm']>20)
        query('set',values=dict(mode=1,target=3))
        def loaded():
            sample=query('sample')
            return 17<sample['rpm']<21 and sample['torque_nm']>3
        wait(loaded)
        query('set',values=dict(volts=19))
        wait(lambda:query('sample')['errors']==16)
        query('set',values=dict(volts=48))
        time.sleep(.1)
        win.actions[255].click()
        wait(lambda:not query('sample')['errors'])
        # Exercise a configuration write before the ordinary idle IAP path.
        wait(lambda:not win.busy and query("sample")["state"]==1)
        win.bar.tabs.setCurrentIndex(1)
        params=win.parameters
        params.values[0x2279].setText("21")
        params.write_one(0x2279)
        wait(lambda:not params.pending)
        assert "写入成功" in params.status.text(),params.status.text()
        from simulator import FW
        from PySide6.QtCore import QPoint, QPointF, Qt, QMimeData, QUrl
        from PySide6.QtGui import QDragEnterEvent, QDropEvent
        wait(lambda:not win.busy and query("sample")["state"]==1)
        win.bar.tabs.setCurrentIndex(win.panels.index(win.iap))
        panel=win.iap
        assert panel.isVisible() and not query('sample')['enabled']
        data=QMimeData()
        data.setUrls([QUrl.fromLocalFile(str(FW/'build/c3_app.bin'))])
        args=Qt.CopyAction,data,Qt.LeftButton,Qt.NoModifier
        pos=panel.file.mapTo(panel,QPoint(10,10))
        enter=QDragEnterEvent(pos,*args)
        app.sendEvent(panel,enter)
        drop=QDropEvent(QPointF(pos),*args)
        app.sendEvent(panel,drop)
        assert drop.isAccepted() and panel.start.isEnabled() and not panel.active
        progress=[]
        panel.bar.valueChanged.connect(progress.append)
        start=time.monotonic()
        panel.start.click()
        assert panel.active,panel.note.text()
        wait(lambda:not panel.active,45)
        print('IAP',len(panel.image),'bytes',round(time.monotonic()-start,2),'s',progress[:4],progress[-4:],panel.note.text())
        assert progress==sorted(progress) and 99 in progress and progress[-1]==100
        assert not query('sample')['enabled']
        for run in range(2):
            if run:
                panel.start.click()
                assert panel.active and panel.percent.text()=="0%"
                wait(lambda:not panel.active,45)
            assert panel.note.text()=="升级成功！" and panel.percent.text()=="100%",panel.note.text()
            assert panel.start.isEnabled() and not query('sample')['enabled']
            print("PASS verified install",run+1,panel.percent.text())
        win.rate=None
        wait(lambda:win.online and win.rate and win.rate[1]>900)
        print('Post-IAP PDO',win.rate)
        win.bar.tabs.setCurrentIndex(1)
        params.values[0x2040].setText("78")
        params.write_one(0x2040)
        wait(lambda:win.online and params.node==78 and win.last,10)
        assert not any(win.values()) and not query("sample")["enabled"]
        print("PASS automatic rediscovery ID 1 -> 78, zero targets, PWM off")
        query('stop')
        process.wait(4)
        wait(lambda:not win.online)
        assert win.simulation
        print('PASS Qt -> external simulator, load, encoder, undervoltage, clear, stop')
    finally:
        if win:
            win.close()
            wait(lambda:not win.worker)
        if process.poll() is None:
            query('stop')
            process.wait(4)
