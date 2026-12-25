"""Offline regression for a stuck CAN adapter. Never opens WinUSB."""
import multiprocessing as mp
from time import perf_counter, sleep
from PySide6.QtTest import QTest
from app.ui import window
from app.communication.link import Link
from tests.test_console import Loop


class BlockedBus(Loop):
    def __init__(self):
        super().__init__(nodes=(1,))
        self.serial_number = "unit-1"
        self.opens = mp.RawValue("i", 0)
        self.changed = mp.RawValue("b", 0)
        self.mode = mp.RawValue("i", 0)

    def __call__(self, **kwargs):
        assert kwargs.pop("serial_number", self.serial_number) == self.serial_number
        self.opens.value += 1
        assert kwargs["one_shot"]
        self.nodes = (78,) if self.changed.value else (1,)
        expected = (500000, 2000000) if self.changed.value else (1000000, 4000000)
        self.match = (kwargs["bitrate"], kwargs["data_bitrate"]) == expected
        return self

    def send(self, frame):
        if 0x601 <= frame.can_id <= 0x67f:
            assert frame.data == bytes.fromhex("40 17 21 00 00 00 00 00")
            if self.mode.value != 7 and self.match:
                super().send(frame)
            return
        assert frame.can_id == 0x100 + self.nodes[0]
        if self.mode.value == 8:
            from app.can_driver import Frame
            self.replies.append(Frame(0x40,bytes(8),is_error=True))
            self.mode.value = 6
            return
        if self.mode.value == 4:
            raise OSError("removed")
        if self.mode.value == 5:
            from app.can_driver import Frame
            self.replies.append(Frame(8,bytes.fromhex("0000040000000001"),is_error=True))
            self.mode.value = 0
        if self.mode.value == 6:
            assert frame.data == bytes(16)
        if self.mode.value == 1:
            sleep(30)
        if self.mode.value == 3:
            return  # USB still completes transfers, node has stopped replying.
        from app.can_driver import Frame
        self.replies.append(Frame(0x190 + self.nodes[0],bytes(16)))

    def recv(self, timeout):
        from app.can_driver import CanEventError
        frame = super().recv(timeout)
        if frame and frame.is_error:
            raise CanEventError(frame)
        return frame

    def close(self):
        if self.mode.value == 2:
            sleep(30)


if __name__ == "__main__":
    app = window.W.QApplication([])
    bus = BlockedBus()
    window.Link = lambda target, node, **kwargs: Link(target, bus, node=1, **kwargs)
    connected = []
    window.Bus.detect = lambda: [{"serial_number":s} for s in connected]
    win = window.Window(auto=False)
    win.show()

    def wait(check, timeout):
        start = perf_counter()
        ticks = 0
        while not check() and perf_counter()-start < timeout:
            QTest.qWait(15)
            sleep(.003)
            ticks += 1
        print("elapsed",round(perf_counter()-start,2),"UI cycles",ticks,flush=True)
        return check()

    for mode in (1, 2, 3, 0):
        bus.mode.value = 0
        win.toggle()
        assert wait(lambda: win.online and win.last, 6)
        bus.mode.value = mode
        if mode == 3:
            assert wait(lambda: win.drive_text.text() == "反馈中断", 1)
            bus.mode.value = 0
            assert wait(lambda: win.drive_text.text() == "已连接", 1)
        if mode != 1:
            win.toggle()
        if not wait(lambda: win.worker is None, 4.5):
            win.worker.process.terminate()
            raise AssertionError(f"blocked worker, mode={mode}")
        assert not win.online
    win.toggle()
    assert wait(lambda: win.online and win.last, 6)
    before = bus.opens.value
    import numpy as np
    observed = []
    push = win.push
    def collect(rows):
        observed.extend(rows[:,0])
        push(rows)
    win.push = collect
    assert wait(lambda: len(observed)>20, 1)
    sleep(.32)  # Suspend the Qt thread only, keep the PDO process running.
    assert wait(lambda: len(observed)>330, 2)
    assert max(np.diff(observed)) < .08
    print("PASS 320 ms UI stall, longest sample gap",round(max(np.diff(observed))*1000,2),"ms")
    # Longer than the old queue. Read exactly once before Qt can do another poll.
    prior = len(observed)
    sleep(1.25)
    for _ in range(10):
        win.poll()
        if len(observed) != prior:
            break
        sleep(.001)  # The writer may still own the shared buffer.
    age = perf_counter() - win.last
    assert age < .1 and len(observed) - prior > 1000
    assert win.worker.samples.overwritten == 0
    print("PASS 1250 ms UI stall, first read age",round(age * 1000,2),"ms")
    win.push = push
    bus.mode.value = 5
    assert wait(lambda: win.can_errors == 1, 2)
    assert win.online and bus.opens.value == before
    win.fields[0].setValue(1.5)
    bus.mode.value = 4
    assert wait(lambda: win.worker is None and win.retry_usb, 3)
    connected.append("unit-2")
    QTest.qWait(1400)
    assert not win.online and bus.opens.value == before
    bus.mode.value = 6
    connected.append("unit-1")
    assert wait(lambda: win.online and win.last, 6)
    assert bus.opens.value == before+1 and not any(win.values())
    win.toggle()
    assert wait(lambda: win.worker is None, 3)
    assert not win.retry_usb
    print("PASS CAN error, unplug, wrong serial, zero reconnect, manual stop")
    win.toggle()
    assert wait(lambda: win.online and win.last, 6)
    for fault in (3, 8, 1):
        before = bus.opens.value
        bus.mode.value = fault
        assert wait(lambda: not win.online and win.retry_usb, 5)
        if fault == 3:
            bus.mode.value = 7  # adapter still present, first re-probe gets no reply
            assert wait(lambda: bus.opens.value > before + 6 and not win.online, 6)
            bus.changed.value = 1
        bus.mode.value = 6
        assert wait(lambda: win.online and win.last and bus.opens.value > before, 8)
        assert win.parameters.node == 78 and win.last_connection[1][:2] == (500000, 2000000)
        print("PASS automatic recovery, fault mode", fault, flush=True)
    win.toggle()
    assert wait(lambda: win.worker is None and not win.retry_usb, 3)
    win.close()
    print("PASS blocked send, blocked close, feedback gap, reconnect")
