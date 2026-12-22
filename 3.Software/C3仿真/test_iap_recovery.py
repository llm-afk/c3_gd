"""Offline IAP link loss and replay, followed by Boot NOR power cuts."""
import os
import sys
import subprocess
import tempfile
from pathlib import Path
from simulator import Bench, FW, HERE

sys.path.insert(0, str(HERE.parent / '电机测试软件'))
from app.communication.iap import McTransfer as Transfer, Upgrade, InstallCheck, HEADER, TAG
from app.can_driver.frame import CanFrame


def exchange(bus, request):
    response = bus.frame(request.can_id, request.data)
    for _ in range(32):
        if response:
            return CanFrame(response.can_id, response.data)
        assert not bus.step().enabled
        response = bus.frame(0xffff)
    raise TimeoutError(request.data[:8])


def info(bus, field=0):
    reply = exchange(bus, CanFrame(0x681, HEADER.pack(0x40,TAG,field,0)))
    assert reply.can_id == 0x501 and reply.data[:4] == HEADER.pack(0x43,TAG,field,0)[:4]
    return HEADER.unpack(reply.data)[3]


def send(bus, job, drop=None):
    tx = Transfer(job)
    while not tx.done:
        assert not bus.step().enabled
        request = tx.request(bus.ms / 1000)
        assert request.can_id == 0x681
        if drop == 'before_commit' and tx.cmd == 3:
            return tx
        reply = exchange(bus, request)
        if ((drop == 'begin' and tx.cmd == 1) or
            (drop == 'half' and tx.cmd == 2 and tx.offset >= len(job.image)//2) or
            (drop == 'commit_ack' and tx.cmd == 3)):
            return tx
        tx.accept(reply)
    return tx


def confirm(bus, tx):
    check = InstallCheck(tx, bus.ms / 1000)
    assert not bus.step(700).enabled
    for _ in range(3):
        check.accept(exchange(bus,check.request(bus.ms / 1000)))
    assert check.done and check.percent == 100
    assert info(bus) == 0 and not bus.step().enabled
    bus.pdo()


def main():
    if not __debug__:
        raise RuntimeError("Assertions required")
    image = (FW/'build/c3_app.bin').read_bytes()
    job = Upgrade(1,image)
    bus = Bench()
    bus.step(50)
    for point in ('begin','half','before_commit','commit_ack'):
        tx = send(bus, job, point)
        assert not tx.done and tx.percent < 100
        if point != 'commit_ack':
            assert not bus.step(2000).enabled
            # A reconnect cannot steal an active transaction.
            retry = exchange(bus, Transfer(job).request(0))
            assert retry.can_id == 0x681 and retry.data == bytes(4)
            assert not bus.step(3100).enabled
            assert info(bus) == 0
        else:
            assert info(bus) == 2
            confirm(bus,tx)
        confirm(bus,send(bus,job))
        print('PASS link loss',point,'offset',tx.offset,'fresh BEGIN -> 100%',flush=True)
    with tempfile.TemporaryDirectory() as folder:
        import ctypes as C
        stage, marker = C.create_string_buffer(len(image)), C.create_string_buffer(16)
        tx = send(bus,job)
        assert bus.lib.snapshot_iap(stage,marker,len(image))
        assert stage.raw == image
        staged = Path(folder)/'stage.bin'
        staged.write_bytes(stage.raw)
        record = Path(folder)/'request.bin'
        record.write_bytes(marker.raw)
        subprocess.run([sys.executable,'-B',FW.parent/'c3_boot/tests/run.py',
                        staged,record],check=True,env=dict(os.environ,C3_POWER_SWEEP="1"))
        confirm(bus,tx)


if __name__ == '__main__':
    main()
