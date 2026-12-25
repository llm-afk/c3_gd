"""Exercise the GD 8 KiB layout, using production FlashDB and the single-partition port."""
from pathlib import Path
import subprocess
import sys
import tempfile

app=Path(__file__).resolve().parents[1]/"c3_app"
sys.path.insert(0,str(app/"tests"))
from model_sources import CONTROL
db=app/"third_party/flashdb"
sources=[s for s in CONTROL if Path(s).name not in ("axis_encoder_pair.c","axis_joint.c")]

with tempfile.TemporaryDirectory() as work:
    exe=Path(work)/"storage.exe"
    flash=Path(work)/"flash.bin"
    snapshots=Path(work)/"cuts.bin"
    sweep="--sweep" in sys.argv
    fixture=["-DGD_SWEEP","../gd/sweep_test.c","platform/gd/gd_sweep.c"] if sweep else ["tests/params_test.c"]
    if sweep and "--short-bc" in sys.argv:
        fixture.append("-DGD_SHORT_BC")
        if "--a2-run" in sys.argv: fixture.append("-DGD_A2_RUN")
        if "--observe20" in sys.argv: fixture.append("-DGD_OBSERVE20")
        if "--plane-test" in sys.argv: fixture.append("-DGD_PLANE_TEST")
        if "--slow-ramp" in sys.argv: fixture.append("-DGD_SLOW_RAMP")
        if "--ramp300" in sys.argv: fixture.append("-DGD_RAMP300")
    if "--zero" in sys.argv:
        fixture=["-DGD_SWEEP","-DGD_ZERO","../gd/zero_test.c","platform/gd/gd_sweep.c"]
        if "--edge10" in sys.argv:
            fixture.extend(["-DGD_EDGE","-DGD_EDGE10"])
            if "--phase-a" in sys.argv: fixture.append("-DGD_PHASE_A")
            if "--full-a" in sys.argv: fixture.append("-DGD_FULL_A")
    subprocess.run(["gcc","-std=c11","-O2","-fshort-enums","-Wno-pointer-to-int-cast",
        "-DC3_GD","-DFDB_EXTERNAL_CRC32","-DC3_ENCODER_LAYOUT=2",
        "-Itests/stubs","-Iaxis","-Iapp","-Iplatform","-Iplatform/gd","-I../gd",
        "-Ithird_party/flashdb/inc","-Ithird_party/flashdb/fal/inc",
        *fixture,"app/sys_params.c","platform/gd/gd_fal.c",*sources,
        *(db/"src"/(n+".c") for n in ["fdb","fdb_kvdb","fdb_utils"]),
        "-o",exe,"-lm"],cwd=app,check=True)
    if "--zero" in sys.argv:
        for case in ("normal","trip","abort"):
            subprocess.run([exe,case],check=True,timeout=15)
        sys.exit(0)
    if sweep:
        for case in ("forward","reverse","expire","loss","abort","current","break","ntc"):
            subprocess.run([exe,case],check=True,timeout=15)
        sys.exit(0)
    def run(action,path=flash):
        subprocess.run([exe,action,path],check=True,timeout=30)
    for action in ["save","load","zero-save","zero-load","node-save-78","node-load-78"]:
        run(action)
        assert flash.stat().st_size==8192
    run("upload","57344")
    run("checkpoints",snapshots)
    count,extra=divmod(snapshots.stat().st_size,8192)
    assert count>=50 and extra==0
    with snapshots.open("rb") as stream:
        for i in range(count):
            flash.write_bytes(stream.read(8192))
            try:
                run("powercut")
            except subprocess.CalledProcessError:
                print("Failed at snapshot",i,"of",count)
                raise
    print("PASS GD 8 KiB FlashDB, GC and",count,"power cuts")
