"""Offline only. Build CONSOLE=1 first. Optional argument selects another Qt console."""
from pathlib import Path
import subprocess, sys, tempfile
gd=Path(__file__).resolve().parent
app=gd.parent/'c3_app'
sys.path.insert(0,str(app/'tests'))
from model_sources import CONTROL,CFLAGS
ui=Path(sys.argv[1]).resolve() if len(sys.argv)>1 else gd.parents[1]/'3.Software/电机测试'
image=app/'build/gd_console/gd_console.bin'
with tempfile.TemporaryDirectory() as tmp:
    exe=Path(tmp)/'check.exe'
    frames=Path(tmp)/'frames.bin'
    subprocess.run(['gcc',*CFLAGS,'-Wno-missing-field-initializers','-Wno-pointer-to-int-cast',
        '-Itests','-Iplatform/gd','-I../gd','-DGD_CONSOLE','-DC3_GD','-DGD_DYNAMIC_PAIR',
        '-DGD_A2_RUN','-DC3_ENCODER_LAYOUT=2',gd/'console_test.c',
        *[s for s in CONTROL if 'axis_encoder_pair.c' not in str(s)],
        'platform/gd/gd_console_ident.c','-lm','-o',exe],cwd=app,check=True)
    import os
    for extra in ({},{"CHECK_ADAPT":"1"},{"CHECK_AB":"1","CHECK_STOP":"1"},{"CHECK_AB":"1","CHECK_LEASE":"1"},{"CHECK_AB":"1"}, *({"CHECK_AB":"1","TEST_POLES":str(p)} for p in (3,7,12,16,50))):
        subprocess.run([exe,frames,image],check=True,timeout=40,env={**os.environ,**extra})
    subprocess.run([sys.executable,'-B','-X','utf8',gd/'console_ui.py',ui,frames,image],check=True)
