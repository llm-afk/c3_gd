"""Local record replay only. No J-Link or CAN access."""
from pathlib import Path
import sys,subprocess,tempfile
lab=Path(__file__).resolve().parent
fw=lab.parents[1]/'2.Firmware/encoder_research'
def run(*args):
    subprocess.run(args,cwd=lab,check=True)
with tempfile.TemporaryDirectory() as td:
    exe=Path(td)/'replay.exe'
    for h in (1,16):
        run('gcc','-std=c11','-O2','-DREPLAY',f'-DH={h}','b_lut.c','-o',exe)
        for i in (10,20,30):
            run(exe,f'records/FixedB{i}_242/raw.bin',f'v_{i}_{h}.bin')
    run('gcc','-std=c11','-O2',fw/'profiles/Rev/tests/nojump.c','-o',exe)
    run(exe,'records/FixedB20rev_484/raw.bin')
run(sys.executable,'-B','eval_b.py')
run(sys.executable,'-B','reverseplot.py')
