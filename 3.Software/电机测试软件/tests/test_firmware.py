"""Offline round trip between the Python codec and the C3 host-side motor model."""
import argparse
import ctypes as C
import multiprocessing as mp
from pathlib import Path
import runpy
import subprocess
import tempfile

from app.communication import protocol as wire, sdo
from app.communication.drive_status import CALIBRATE, DISABLE, ENABLE, IDENTIFY, ZERO, fault_labels


# Inspect the exact dictionary linked into the model, including entries whose
# value cannot be read until a calibration or identification has succeeded.
MODEL_SOURCE = """
#include "pdo_test.c"
API int sim_descriptor(unsigned i, uint8_t info[2])
{
    if (i >= ODObjsCount) return -1;
    const OD_entry_t *e = &ODList[i];
    info[0] = e->datasize;
    info[1] = !!(e->attribute & ATTR_W);
    return (e->attribute & ATTR_R) ? e->index : 0;
}
"""


def check_dictionary(sim, exchange):
    expected = {}
    info = (C.c_uint8 * 2)()
    i = 0
    while (index := sim.sim_descriptor(i, info)) >= 0:
        if index:
            assert index not in expected, hex(index)
            expected[index] = (info[0], bool(info[1]))
        i += 1
    assert len(expected) == 66 and sum(editable for _, editable in expected.values()) == 40
    assert tuple(sdo.ENTRIES) == tuple(expected), "SDO display order differs from the readable C OD"
    assert expected == {idx: (entry.size, entry.writable) for idx, entry in sdo.ENTRIES.items()}

    words = {0x2110, 0x2111, 0x2117, 0x211C, 0x211D, 0x2504, 0x2505, 0x2506, 0x2507}
    for index, (size, editable) in expected.items():
        request = sdo.read_request(index)
        response = exchange(0x601, request)
        value = sdo.decode_response(request, response)
        if index in (0x2532, 0x2533):
            assert value == 0.0, hex(index)
        assert response[0] == {1: 0x4F, 2: 0x4B, 4: 0x43}[size], hex(index)
        assert type(value) is (float if size == 4 and index not in words else int), hex(index)
        if editable and index not in (0x2002, 0x2104):
            write = sdo.write_request(index, value)
            assert write[4:] == response[4:], hex(index)
            assert sdo.decode_response(write, exchange(0x601, write)) is True, hex(index)
            assert exchange(0x601, request) == response, hex(index)


def exercise(library):
    sim = C.CDLL(str(library))
    sim.sim_init.restype = sim.sim_step.restype = None
    sim.sim_step.argtypes = [C.c_uint]
    sim.sim_frame.argtypes = [C.c_uint16, C.c_char_p, C.c_uint, C.c_void_p]
    sim.sim_init()

    def exchange(can_id, data):
        reply = C.create_string_buffer(64)
        size = sim.sim_frame(can_id, data, len(data), reply)
        return reply.raw[:size]

    def action(code, accepted=True):
        reply = exchange(0x601, wire.command_bytes(code))
        assert wire.is_control_response(reply)
        assert reply == (wire.ACK if accepted else bytes.fromhex("80 02 20 00 00 00 00 00"))
        sim.sim_step(10)

    def pwm_enabled():
        state = exchange(0x601, bytes.fromhex("40 10 21 00 00 00 00 00"))
        assert state[:4] == bytes.fromhex("43 10 21 00")
        return state[7]

    def transfer(request, rejected=False):
        response = exchange(0x601, request)
        if not rejected:
            return sdo.decode_response(request, response)
        assert response == b"\x80" + request[1:4] + bytes(4)
        try:
            sdo.decode_response(request, response)
        except sdo.Rejected:
            return
        raise AssertionError("SDO abort interpreted as a successful transfer")

    check_dictionary(sim, exchange)
    assert exchange(0x601, bytes.fromhex("40 00 20 00 00 00 00 00")) == bytes.fromhex("4b 00 20 00 00 00 00 00")
    # Exercise the actual OD write path even if an object cannot currently be read.
    for index, entry in sdo.ENTRIES.items():
        if not entry.writable:
            transfer(sdo.write_request(index, 1), rejected=True)
    for index, invalid in ((0x2206, 2), (0x2205, 0), (0x2040, 0), (0x2040, 128), (0x2255, 2), (0x2256, 2), (0x2226, 2)):
        previous = transfer(sdo.read_request(index))
        transfer(sdo.write_request(index, invalid), rejected=True)
        assert transfer(sdo.read_request(index)) == previous
    for index, default, new in ((0x2270,150,120),(0x2271,100,90),(0x2272,150,125),(0x2273,70,64),(0x2279,20,24),(0x227A,70,60)):
        request = sdo.read_request(index)
        assert transfer(request) == default
        assert transfer(sdo.write_request(index,new)) is True and transfer(request) == new
        transfer(sdo.write_request(index,0), rejected=True)
        assert transfer(request) == new
        assert transfer(sdo.write_request(index,default)) is True
    modulation = sdo.read_request(0x2201)
    previous = transfer(modulation)
    new = 0.875 if previous != 0.875 else 0.75
    change = sdo.write_request(0x2201, new)
    assert transfer(change) is True and transfer(modulation) == new
    assert transfer(sdo.write_request(0x2201, 1.25))
    assert transfer(modulation) == 1.25
    assert transfer(sdo.write_request(0x2201, previous)) is True
    assert transfer(modulation) == previous

    # Reading save status must not initiate storage, even after a RAM change.
    assert transfer(sdo.read_request(0x2104)) == 2  # single-key save completed
    transfer(sdo.write_request(0x2104, 2), rejected=True)
    assert transfer(sdo.write_request(0x2104, 1)) is True
    sim.sim_step(10)
    assert transfer(sdo.read_request(0x2104)) == 2  # OP_SUCCESS in the storage stub
    assert transfer(sdo.write_request(0x2002, 0xAB00 | DISABLE)) is True
    sim.sim_step(10)
    assert transfer(sdo.read_request(0x2002)) == 0xAB00

    target = wire.target_bytes((.001, .0125, .03125, 2, .25))
    assert len(target) == 16 and not exchange(0x102, target)
    assert not exchange(0x101, target + bytes(4))
    assert exchange(0x601, wire.FAULT_QUERY) == wire.FAULT_HEADER + bytes(4)
    reply = exchange(0x101, target)
    assert len(reply) == 20 and wire.feedback(reply)[3:] == (23., 23., 0)
    action(ENABLE)
    assert pwm_enabled() == 1
    transfer(change, rejected=True)
    assert transfer(modulation) == previous
    assert abs(wire.feedback(exchange(0x101, target))[2]) > 0

    # An invalid target still gets a reply. A good PDO in the same tick cannot mask it.
    invalid = wire.target_bytes((float("nan"), 0, 0, 0, 0))
    assert len(exchange(0x101, invalid)) == len(exchange(0x101, target)) == 20
    sim.sim_step(10)
    assert pwm_enabled() == 0
    action(ZERO)
    action(CALIBRATE)
    action(DISABLE)
    assert pwm_enabled() == 0
    assert exchange(0x601, wire.FAULT_QUERY) == wire.FAULT_HEADER + (12).to_bytes(4, "little")
    mask = wire.feedback(exchange(0x101, target))[-1]
    assert mask == 1 << 12 and fault_labels(mask, None) == ["12   编码器未校准"]
    action(ENABLE, False)
    action(IDENTIFY, False)
    action(CALIBRATE)
    sim.sim_step(16000)
    assert not pwm_enabled() and wire.feedback(exchange(0x101, target))[-1] == 0


def main():
    if not __debug__:
        raise SystemExit("Run this regression without Python -O")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--firmware", type=Path,
                        default=Path(__file__).resolve().parents[3] / "2.Firmware" / "c3_app")
    fw = parser.parse_args().firmware.resolve()
    model = runpy.run_path(str(fw / "tests/model_sources.py"))
    with tempfile.TemporaryDirectory() as tmp:
        library = Path(tmp) / "pdo_model.dll"
        source = Path(tmp) / "model.c"
        source.write_text(MODEL_SOURCE, encoding="ascii")
        subprocess.run(["gcc", *model["CFLAGS"], "-shared", "-fPIC", "-DPDO_SIM", "-Itests",
                        source, *model["CONTROL"], "-lm", "-o", library],
                       cwd=fw, check=True, timeout=60)
        # On Windows the DLL must be unloaded before removing the temporary folder.
        process = mp.get_context("spawn").Process(target=exercise, args=(library,))
        process.start()
        process.join(30)
        if process.is_alive():
            process.kill()
            process.join()
        if process.exitcode:
            raise SystemExit(f"C3 model failed ({process.exitcode})")
    print("PASS Python/C3 model: 66 objects in OD order, 38 configuration parameters + 2 RW commands, explicit reads and rejection")
    print("PASS Python/C3 model: PDO 16->20, SDO, invalid target, calibration fault and recovery")


if __name__ == "__main__":
    main()
