"""Exercise the GD 8 KiB layout, using production FlashDB and the single-partition port."""
from pathlib import Path
import subprocess
import sys
import tempfile

app=Path(__file__).resolve().parents[1]/"c3_app"
sys.path.insert(0,str(app/"tests"))
from model_sources import CONTROL
db=app/"third_party/flashdb"
sources=[s for s in CONTROL if Path(s).name!="axis_encoder_pair.c"]

with tempfile.TemporaryDirectory() as work:
    exe=Path(work)/"storage.exe"
    flash=Path(work)/"flash.bin"
    snapshots=Path(work)/"cuts.bin"
    subprocess.run(["gcc","-std=c11","-O2","-fshort-enums","-Wno-pointer-to-int-cast",
        "-DC3_GD","-DFDB_EXTERNAL_CRC32","-DC3_ENCODER_LAYOUT=2",
        "-Itests/stubs","-Iaxis","-Iapp","-Iplatform","-Iplatform/gd","-I../gd",
        "-Ithird_party/flashdb/inc","-Ithird_party/flashdb/fal/inc",
        "tests/params_test.c","app/sys_params.c","platform/gd/gd_fal.c",*sources,
        *(db/"src"/(n+".c") for n in ["fdb","fdb_kvdb","fdb_utils"]),
        "-o",exe,"-lm"],cwd=app,check=True)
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
