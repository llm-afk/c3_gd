"""Build the host simulation and an SRAM-only Cortex-M4 test. Does not access a probe."""
from pathlib import Path
import subprocess
from model_sources import APP, CONTROL, CFLAGS

def main():
    out = APP / 'build' / 'can_ram'
    out.mkdir(exist_ok=True, parents=True)
    sources = ['tests/can_ram_test.c', 'app/com_can.c', *(s for s in CONTROL
        if str(s) not in ('tests/update_mock.c',))]
    def run(*cmd, **kw):
        return subprocess.run(cmd, cwd=APP, check=True, **kw)
    host=out/'model.exe'
    run('gcc', *CFLAGS, *sources, '-lm', '-o', host)
    with (out/'host-model.txt').open('w') as log:
        run(host, stdout=log)
    print((out/'host-model.txt').read_text().splitlines()[-1])
    elf=out/'can_ram.elf'
    run('arm-none-eabi-gcc', *CFLAGS, '-g', '-mcpu=cortex-m4','-mthumb',
        '-mfpu=fpv4-sp-d16','-mfloat-abi=hard','-ffunction-sections','-fdata-sections',
        '-nostartfiles','--specs=nosys.specs','-Wl,--gc-sections','-Ttests/can_ram.ld',
        *sources,'-lm','-o',elf)
    run('arm-none-eabi-size',elf)
    run('arm-none-eabi-objcopy','-O','binary',elf,out/'can_ram.bin')
    syms=run('arm-none-eabi-nm',elf,capture_output=True,text=True).stdout
    print(*(l for l in syms.splitlines() if l.endswith((' ram_start',' report',' __bss_end__'))),sep='\n')
if __name__=='__main__':
    main()
