"""Build outside the production tree. Python 3.11+, GNU Arm, mingw32-make."""
from pathlib import Path
import subprocess,shutil,tempfile,sys,json,hashlib,zipfile
here=Path(__file__).resolve().parent
scope=here
here=scope.parent/'encoder_fixture'
src=here.parent
out=src.parent/'3.Software/九路示波器'
def change(file,*pairs):
 t=file.read_text(encoding='utf-8-sig')
 for a,b in pairs:
  assert a in t,a
  t=t.replace(a,b)
 file.write_text(t,encoding='utf8')
with tempfile.TemporaryDirectory() as temp:
 root=Path(temp)
 base='a0141122bce164ab63a534b7ef1951baf0b3aff3'
 subprocess.run(['git','-C',src.parent,'archive','--format=zip','-o',root/'tree.zip',base+':2.Firmware','gd','tools','c3_app','c3_boot'],check=True)
 with zipfile.ZipFile(root/'tree.zip') as z:z.extractall(root)
 subprocess.run(['git','apply','--whitespace=nowarn',here/'base.patch'],cwd=root,check=True)
 app=root/'c3_app'
 shutil.copytree(here/'extra',app,dirs_exist_ok=True)
 # Keep Unicode worktree paths out of the MinGW command line.
 change(root/'tools/package_bin.py',('git_output(repo, "rev-parse", "HEAD")',
        f'git_output({ascii(str(src))}, "rev-parse", "HEAD")'))
 for file in (here/'fw').glob('*'):
  if file.suffix in ['.h','.c']:shutil.copyfile(file,app/'platform/gd'/file.name)

 gd=app/'platform/gd'
 def splice(file,start,end,new):
  text=file.read_text(encoding='utf8')
  i=text.index(start)
  file.write_text(text[:i]+new+text[text.index(end,i):],encoding='utf8')
 # No motor tasks, parameter loads, CAN commands or calibration state machine.
 main=app/'app/main.c'
 main.write_text(main.read_text(encoding='utf8').split('int main(void)')[0]+'''
int main(void) {
    SEGGER_RTT_Init();
    Peripherals_Init();
    __enable_irq();
    for (;;) __WFI();
}
''',encoding='utf8')
 board=gd/'gd_board.c'
 splice(board,'        static const uint8_t planes[]','        if (!GD_KTH_ENABLE_A','')
 change(board,('kth_setup_axis(i,planes[i],&ch->axis)','kth_read_reg(i,0x19,&ch->axis)'))
 splice(board,'static void pwm_enable(bool enable)','static axis_fault_t reason','static void pwm_enable(bool enable) { (void)enable; gd_gate_off(); }\n')
 splice(board,'#if defined(GD_SWEEP) || defined(GD_CONSOLE)\n    // Timer idle','// TIMER0 TRGO -> TIMER2','    pins_off();\n}\n\n')
 splice(board,'#ifdef GD_ABC_RAW\n#define FAST_FORMAT','#endif\n#endif\n\nstatic volatile bool busy;', (scope/'stream.h').read_text())
 splice(board,'// Terminal, disarmed fixture state','// Slow-task backstop','')
 splice(board,'    if(gd_sweep_active()){','    axis_fast_loop();','')
 change(board,('    axis_fast_loop();','    // Passive acquisition only, same TIMER0 interrupt as the control loop.'))
 # Preserve the payload on malformed frames for diagnostics, never feed it to control.
 change(gd/'kth.c',('ch->status = kth_angle(frame, &ch->raw);','ch->raw=(uint16_t)(frame>>8); ch->status = kth_angle(frame, &ch->raw);'))
 dma=gd/'kth_dma.h'
 change(dma,('#include "dual.h"',''),('    init_xy();',''))
 splice(dma,'    if(i<2){\n        DMA_CHMADDR','    DMA_CHCTL(dma,tx)=','    DMA_CHMADDR(dma,tx)=(uintptr_t)&zero_word;\n')
 splice(dma,'        unsigned special=0;', '        launched=received=0;', '        kth_decode(&prepared,words,stamp,received);\n')
 bus=gd/'kth_bus.c'
 bus.write_text(bus.read_text().split('#include "kth_dma.h"')[0]+'#include "kth_dma.h"\n#endif\n')
 for name,target,args in [('c3_boot','gd',[]),('c3_app','kth_abc_raw',['ABC_RAW=1'])]:
  subprocess.run(['mingw32-make','-s','-j6','-f','../gd/gd.mk','PYTHON='+sys.executable,*args],cwd=root/name,check=True)
  file=root/name/'build'/target/('gd_boot.bin' if not args else target+'.bin')
  if not args:boot=file.read_bytes()
  else:image=boot.ljust(8192,b'\xff')+file.read_bytes()
 syms=subprocess.check_output(['arm-none-eabi-nm',file.with_suffix('.elf')],text=True)
 addr=next(int(s.split()[0],16) for s in syms.splitlines() if s.endswith(' _SEGGER_RTT'))

 assert not any((' '+n+'\n') in syms for n in ('gd_gate_arm_checked','kth_configure','init_xy','axis_fast_loop','fixture_b_program'))
 (out/'scope.bin').write_bytes(image)
 (out/'scope.json').write_text(json.dumps(dict(hz=10000,fmt='<II9fIHH',rtt=addr,boot_size=len(boot),sha256=hashlib.sha256(image).hexdigest()),indent=2))
