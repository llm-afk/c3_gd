"""Read the existing bench stream without opening another device or SSH connection."""
import json
import time
import zlib
from multiprocessing.shared_memory import SharedMemory


def bench_snapshot(simulation, sample=None, *, now=None, name="C3MotorBench_v1"):
    now = time.perf_counter_ns() if now is None else now
    empty = dict(source="simulation" if simulation else "platform", bench=None,
                 meter=None, encoder=None, drive=None, supply=None, route=None)
    if simulation:
        if not sample or not 0 <= now-sample["laptop_ns"] < 300_000_000:
            return empty
        common = dict(sim_ms=sample["ms"], laptop_ns=sample["laptop_ns"])
        return dict(empty, bench="500", pwm_enabled=sample.get("enabled"),
                    axis_state=sample.get("state"), errors=sample.get("errors"),
                    encoder=dict(common, angle=sample["counts"]*360/8388608,
                                 counts=sample["counts"],rpm=sample["rpm"]),
                    meter=dict(common,torque_nm=sample["torque_nm"]),
                    drive=dict(common,load_nm=sample["load_nm"],friction_nm=sample["friction_nm"]),
                    supply=dict(common,voltage=sample["volts"]))
    try:
        memory=SharedMemory(name=name)
        try:
            buf=bytes(memory.buf[:8192])
        finally:
            memory.close()
        n=int.from_bytes(buf[:4],"little")
        raw=buf[8:8+n]
        if not 0<n<=8184 or len(raw)!=n or zlib.crc32(raw)!=int.from_bytes(buf[4:8],"little"):
            return empty
        frame=json.loads(raw)
        if frame["schema"]!=1 or not 0<=now-frame["laptop_ns"]<500_000_000:
            return empty
        def get(key, ttl_ms):
            item=frame["data"].get(key)
            if item and 0<=now-item["laptop_ns"]<ttl_ms*1_000_000:
                return item
        if not get("ssh",3000):
            return empty
        empty["supply"]=get("dc",500)
        route=get("fl",1500)
        bench=frame["bench"]
        if bench not in ("500","50") or not route or route["channel"]!={"50":1,"500":2}[bench]:
            return empty
        return dict(empty,bench=bench,route=route,meter=get("wh",500),
                    encoder=get("enc"+bench,500),drive=get(bench,500))
    except (OSError, KeyError, TypeError, AttributeError, ValueError, OverflowError):
        return empty
