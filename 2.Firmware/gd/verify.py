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
    indices = [1,2] if key=="boot" else [1,2,11,14,15,28,29,34,36,43,70,72,73]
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
    run(*flags,"-Ic3_app/platform/gd","gd/kth_test.c","c3_app/platform/gd/kth.c")
    run(exe)
    run(*flags,"-Ic3_app/platform/gd","-Ic3_app/axis","gd/power_test.c")
    run(exe)
    appflags = [*flags,"-Ic3_app/tests/stubs","-Ic3_app/axis","-Ic3_app/app","-Ic3_app/platform/gd"]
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
