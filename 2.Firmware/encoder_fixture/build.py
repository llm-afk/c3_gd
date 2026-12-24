"""Build outside the production tree. Python 3.11+, GNU Arm, mingw32-make."""
from pathlib import Path
import subprocess,shutil,tempfile,sys,json,hashlib,zipfile
here=Path(__file__).resolve().parent
external='--external-254d' in sys.argv
if external:sys.argv.remove('--external-254d')
src=Path(sys.argv[1]).resolve() if len(sys.argv)>1 else here.parent
out=here.parents[1]/'3.Software/编码器校准工装'
if external:out=out/'external_254d'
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
 change(root/'gd/gd.mk',('--repo .',f'--repo "{src.as_posix()}"'))
 for file in (here/'fw').glob('*'):
  if file.suffix in ['.h','.c']:shutil.copyfile(file,app/'platform/gd'/file.name)
 if external:
  # This fixture has a separate winding trip. Keep board NTC and all other trips.
  change(app/'axis/axis_protection.c',
    ('    active = ntc_trip(active, f->motor_c, c->motor_trip_c, AXIS_FAULT_TEMPERATURE);',
     '    // Winding protection is external on this fixture only.'))
  change(root/'gd/gd.mk',('-DGD_DRAG_ABC -DGD_KTH_ENABLE_A=1','-DFIXTURE_EXTERNAL_254D -DGD_DRAG_ABC -DGD_KTH_ENABLE_A=1'))
 change(root/'gd/gd.mk',('-DGD_DRAG_ABC -DGD_KTH_ENABLE_A=1 -DGD_KTH_A_AXIS=8 -DGD_KTH_B_AXIS=8','-DGD_SCOPE_200 -DGD_DRAG_ABC -DGD_KTH_ENABLE_A=1 -DGD_KTH_A_AXIS=6 -DGD_KTH_B_AXIS=6'))
 change(app/'app/main.c',('static void main_task','#include "fixture.h"\nstatic void main_task'),
 ('        sys_can_tick(xTaskGetTickCount());','        fixture_poll();'),
 ('    com_can_init();',''),('        TASK(com_can_task,    can_stack,    2),',''),
 ('        TASK(sys_params_task, params_stack, 1),',''),('    static StackType_t can_stack[384];',''),('    static StackType_t params_stack[512];',''))
 change(app/'app/sys_params.c',('    if (state != COLD) return sys_fb.calibrated;','    state=IDLE; return false; // Fixture uses compile-time settings only.'))
 change(app/'axis/axis.c',
  ('if (fb.state==AXIS_SWEEP) gd_sweep_end(fault!=AXIS_FAULT_NONE);','if (fb.state==AXIS_SWEEP) { extern volatile uint32_t diag10[8]; diag10[5]=1u<<31|((uint32_t)fault<<16)|(uint32_t)result; gd_sweep_end(fault!=AXIS_FAULT_NONE); }'),
  ('} else if (changed || cmd->state != fb.state) {','} else if (changed || cmd->state != fb.state) { extern volatile uint32_t diag10[8]; if(fb.state==AXIS_SWEEP) diag10[6]|=0x10000000u|((unsigned)changed<<24)|((unsigned)cmd->state<<16);'))
 change(app/'app/sys_control.c',
  ('select_state(AXIS_IDLE);','do { extern volatile uint32_t diag10[8]; if(axis_cmd.state==AXIS_SWEEP)diag10[6]|=__LINE__; select_state(AXIS_IDLE); } while(0);'),
  ('axis_publish(hold ? &off : &axis_cmd, accept_result);','if(hold && axis_cmd.state==AXIS_SWEEP){extern volatile uint32_t diag10[8];diag10[6]|=0x40000000u;} axis_publish(hold ? &off : &axis_cmd, accept_result);'))
 for name,target,args in [('c3_boot','gd',[]),('c3_app','gd_drag_abc',['ID_DRAG=1','DRAG_ABC=1'])]:
  subprocess.run(['mingw32-make','-s','-j6','-f','../gd/gd.mk','PYTHON='+sys.executable,*args],cwd=root/name,check=True)
  file=root/name/'build'/target/('gd_boot.bin' if not args else target+'.bin')
  if not args:boot=file.read_bytes()
  else:image=boot.ljust(8192,b'\xff')+file.read_bytes()
 syms=subprocess.check_output(['arm-none-eabi-nm',file.with_suffix('.elf')],text=True)
 addr=next(int(s.split()[0],16) for s in syms.splitlines() if s.endswith(' _SEGGER_RTT'))
 out.mkdir(exist_ok=True)
 (out/'fixture.bin').write_bytes(image)
 (out/'image.json').write_text(json.dumps(dict(**({'external_uid':'254D53364836510454483342'} if external else {}),id_a=20,rpm=600,hz=10000,initial_b_ctrl=8,manual_b_mtp=1,mask=2,ctrl=24,voltage=[20,70],words=38,gain=['0xB4','0xB4','0x00'],rtt=addr,boot_size=len(boot),sha256=hashlib.sha256(image).hexdigest()),indent=2))
