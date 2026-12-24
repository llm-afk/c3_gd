"""Build and verify both GD images offline. No probe or CAN access."""
from pathlib import Path
from struct import unpack_from
import shutil
import subprocess
import sys
import tempfile
import zlib

root = Path(__file__).resolve().parents[1]
make = shutil.which("mingw32-make") or "make"
def run(*args):
    subprocess.run(args, cwd=root, check=True, timeout=240)

for key, addr, limit in (("boot",0x08000000,7168), ("app",0x08002000,57344)):
    run(make,"-s","-j5","-C","c3_"+key,"-f","../gd/gd.mk","PYTHON="+sys.executable)
    image = root / ("c3_"+key) / "build/gd" / ("gd_"+key+".bin")
    data = image.read_bytes()
    assert len(data)<=limit and zlib.crc32(data[:-4])==unpack_from("<I",data,len(data)-4)[0]
    vectors = unpack_from("<84I",data)
    assert vectors[0]==0x20008000
    if key=="boot":
        assert unpack_from("<4I",data,0x220)==(0x31423343,0x08001c00,0x08010000,57344)
    indices = [1,2] if key=="boot" else [1,2,11,14,15,34,36,43,45]
    handlers = {vectors[i] for i in indices}
    assert len(handlers)==len(indices) and all(addr<x<addr+len(data)-39 and x&1 for x in handlers)
    print("PASS",key,len(data),"bytes, vectors and CRC",flush=True)
    if key=="app":
        report=subprocess.check_output(["arm-none-eabi-size",image.with_suffix(".elf")],text=True)
        _,init,bss=map(int,report.splitlines()[-1].split()[:3])
        print(f"App free {limit-len(data)} B, static RAM {init+bss} B, "
              f"free after MSP reserve {30*1024-init-bss} B",flush=True)

with tempfile.TemporaryDirectory() as temp:
    exe = Path(temp)/"test.exe"
    flags = ["gcc","-std=c11","-DC3_GD","-Wall","-Wextra","-Werror","-O2","-Igd","-o",exe]
    for gap,enable_a in ((2,0),(1,1),(2,1),(3,1)):
        run(*flags,f"-DGD_KTH_ENABLE_A={enable_a}",f"-DGD_AB_GAP_SLOTS={gap}","-Ic3_app/platform/gd","gd/kth_test.c","c3_app/platform/gd/kth.c")
        run(exe)
    for mode in ([],["-DGD_DYNAMIC_PAIR"],["-DGD_DYNAMIC_PAIR","-DGD_SCOPE_A"]):
        run(*flags,*mode,"-Ic3_app/platform/gd","-Ic3_app/axis","gd/power_test.c")
        run(exe)
    appflags = [*flags,"-Ic3_app/tests/stubs","-Ic3_app/axis","-Ic3_app/app","-Ic3_app/platform/gd"]
    run(*appflags,"-DGD_SWEEP","-DGD_VPROBE","-DGD_FLUX_PROBE","-DGD_DYNAMIC_PAIR",
        "-DGD_SHORT_BC","-DGD_A2_RUN","-DC3_ENCODER_LAYOUT=2","gd/flux_test.c",
        "c3_app/axis/axis_defaults.c","c3_app/axis/axis_current_loop.c","c3_app/axis/axis_misc.c","-lm")
    run(exe)
    for fault in ("s","c","h"):
        run(exe,fault)
    run(*appflags,"-DGD_ID_DRAG","-DGD_A2_RUN","-DC3_ENCODER_LAYOUT=2","gd/hold_model.c",
        "c3_app/axis/axis_defaults.c","c3_app/axis/axis_current_loop.c","c3_app/axis/axis_misc.c","-lm")
    run(exe)
    run(*appflags,"c3_app/tests/motor_matrix_test.c","c3_app/axis/axis_defaults.c",
        "c3_app/axis/axis_misc.c","c3_app/axis/axis_current_loop.c",
        "c3_app/axis/axis_offline_ident.c","c3_app/axis/axis_resistance.c","-lm")
    run(exe)
    run(*appflags,"gd/voltage_sweep_test.c","c3_app/axis/axis_misc.c","-lm")
    run(exe)
    run(*appflags,"-DGD_SWEEP","-DGD_ID_DRAG","-DGD_SHORT_BC","-DGD_A2_RUN","-DC3_ENCODER_LAYOUT=2",
        "gd/id_drag_test.c","c3_app/axis/axis_defaults.c","c3_app/axis/axis_current_loop.c","c3_app/axis/axis_misc.c","-lm")
    run(exe)
    run(*appflags,"gd/runtime_test.c","c3_app/app/sys_led.c","-lm")
    run(exe)
    run(*appflags,"-DFDB_EXTERNAL_CRC32","gd/compact_test.c","c3_app/app/c3_image.c","c3_app/app/od.c")
    run(exe)
    run(*appflags,"-DC3_ENCODER_LAYOUT=2","c3_app/tests/geometry_test.c",
        "c3_app/axis/axis_defaults.c","c3_app/axis/axis_encoder.c","c3_app/axis/axis_misc.c","-lm")
    run(exe)
    run(*flags,"-Ic3_boot/app","c3_boot/tests/iap_test.c","c3_boot/app/iap.c","c3_boot/app/c3_image.c")
    run(exe,image)

run(sys.executable,"-B","gd/storage_test.py")
run(sys.executable,"-B","gd/storage_test.py","--sweep")
run(make,"-s","-j5","-C","c3_app","-f","../gd/gd.mk","SWEEP=1","PYTHON="+sys.executable)
run(make,"-s","-j5","-C","c3_app","-f","../gd/gd.mk","ID_DRAG=1","PYTHON="+sys.executable)
drag=(root/"c3_app/build/gd_id_drag/gd_id_drag.bin").read_bytes()
assert len(drag)<=57344 and drag[-12:-4]==b"C3APP001"
assert zlib.crc32(drag[:-4])==unpack_from("<I",drag,len(drag)-4)[0]
dv=unpack_from("<84I",drag)
assert dv[0]==0x20008000 and all(0x08002000<dv[i]<0x08002000+len(drag)-39 and dv[i]&1 for i in indices)
run(sys.executable,"-B","gd/if_bench_test.py")
print("PASS ID drag image, vectors and CRC",len(drag))
bench=root/"c3_app/build/gd_sweep/gd_sweep.bin"
payload=bench.read_bytes()
assert len(payload)<=57344 and zlib.crc32(payload[:-4])==unpack_from("<I",payload,len(payload)-4)[0]
assert payload[-12:-4]==b"C3APP001"
vectors=unpack_from("<84I",payload)
assert vectors[0]==0x20008000 and all(0x08002000<vectors[i]<0x08002000+len(payload)-39 and vectors[i]&1 for i in indices)
for target in (image,bench):
    symbols=subprocess.check_output(["arm-none-eabi-nm",target.with_suffix(".elf")],text=True)
    assert ("gd_sweep_trace" in symbols)==(target==bench)
print("PASS isolated sweep image, vectors and CRC",len(payload),hex(zlib.crc32(payload[:-4])))

run(make,"-s","-j5","-C","c3_app","-f","../gd/gd.mk","FLUX_PROBE=1","PYTHON="+sys.executable)
flux=(root/"c3_app/build/gd_flux_probe/gd_flux_probe.bin").read_bytes()
assert len(flux)<=57344 and flux[-12:-4]==b"C3APP001"
assert zlib.crc32(flux[:-4])==unpack_from("<I",flux,len(flux)-4)[0]
print("PASS flux image CRC",len(flux))
run(sys.executable,"-B","gd/flux_matrix.py")

run(make,"-s","-j5","-C","c3_app","-f","../gd/gd.mk","FLUX_SHORT=1","PYTHON="+sys.executable)
short=(root/"c3_app/build/gd_flux_probe_short/gd_flux_probe_short.bin").read_bytes()
assert len(short)<=57344 and short[-12:-4]==b"C3APP001"
assert zlib.crc32(short[:-4])==unpack_from("<I",short,len(short)-4)[0]
print("PASS short flux image CRC",len(short))
run(sys.executable,"-B","gd/flux_matrix.py","--short")
