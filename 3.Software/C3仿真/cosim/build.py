from pathlib import Path
import subprocess, os, sys
HERE=Path(__file__).resolve().parent
FW=HERE.parents[2]/'2.Firmware'/'c3_app'
DLL=HERE.parent/'build'/'c3_foc.dll'
if __name__=='__main__':
    DLL.parent.mkdir(exist_ok=True)
    gcc=Path('C:/msys64/ucrt64/bin/gcc.exe')
    flags=[]
    if len(sys.argv)>1:
        include=Path(sys.argv[1]).resolve()
        if not (include/'DllHeader.h').exists(): raise ValueError(include)
        flags=['-DPLECS_SDK','-I'+str(include)]
    subprocess.run([gcc,'-std=c11','-Wall','-Wextra','-Werror','-O2','-shared','-static-libgcc',
                    '-I'+str(FW/'axis'),*flags,'controller.c',*(FW/'axis'/f for f in
                    ['axis_current_loop.c','axis_misc.c','axis_defaults.c']),'-lm','-o','../build/c3_foc.dll'],
                    cwd=HERE,env=dict(os.environ,PATH=str(gcc.parent)+os.pathsep+os.environ['PATH']),check=True)
    print(DLL)
