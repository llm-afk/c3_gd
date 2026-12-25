"""Build outside the production tree. Python 3.11+, GNU Arm, mingw32-make."""
from pathlib import Path
import subprocess,shutil,tempfile,sys,json,hashlib,zipfile
here=Path(__file__).resolve().parent
lane_a='--lane-a' in sys.argv
if lane_a:sys.argv.remove('--lane-a')
dual='--lane-ab' in sys.argv
if dual:sys.argv.remove('--lane-ab')
if dual and lane_a:raise SystemExit('select one calibration mode')
if any(arg.startswith('-') for arg in sys.argv[1:]):raise SystemExit('usage: build.py [--lane-a | --lane-ab] [source]')
src=Path(sys.argv[1]).resolve() if len(sys.argv)>1 else here.parent
out=here.parents[1]/'3.Software/编码器校准'
if lane_a:out=out/'lane_a'
if dual:out=out/'lane_ab'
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
 if dual:
  change(root/'gd/gd.mk',('-DGD_DRAG_ABC -DGD_KTH_ENABLE_A=1','-DFIXTURE_AB -DGD_DRAG_ABC -DGD_KTH_ENABLE_A=1'))
 if lane_a:
  change(root/'gd/gd.mk',('-DGD_DRAG_ABC -DGD_KTH_ENABLE_A=1','-DFIXTURE_A -DGD_DRAG_ABC -DGD_KTH_ENABLE_A=1'))
 change(root/'gd/gd.mk',('-DGD_DRAG_ABC -DGD_KTH_ENABLE_A=1 -DGD_KTH_A_AXIS=8 -DGD_KTH_B_AXIS=8','-DGD_SCOPE_200 -DGD_DRAG_ABC -DGD_KTH_ENABLE_A=1 -DGD_KTH_A_AXIS=6 -DGD_KTH_B_AXIS=6'))
 change(app/'app/main.c',('static void main_task','#include "fixture.h"\nstatic void main_task'),
 ('        sys_can_tick(xTaskGetTickCount());','        fixture_poll();'),
 ('    com_can_init();',''),('        TASK(com_can_task,    can_stack,    2),',''),
 ('        TASK(sys_params_task, params_stack, 1),',''),('    static StackType_t can_stack[384];',''),('    static StackType_t params_stack[512];',''))
 change(app/'app/sys_params.c',('    if (state != COLD) return sys_fb.calibrated;','    state=IDLE; return false; // Fixture uses compile-time settings only.'))
 # Apply only to the temporary fixture build, keeping raw telemetry unchanged.
 change(app/'axis/axis_protection.c',
  ('    active = ntc_trip(active, f->motor_c,', '    extern _Bool fixture_motor_absent(void);\n    if (!fixture_motor_absent()) active = ntc_trip(active, f->motor_c,'))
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
 marker=b'GDABGAIN'+bytes([1,180,1,180])
 assert image[8192:-39].count(marker)==1,'gain profile not unique'
 out.mkdir(exist_ok=True)
 (out/'fixture.bin').write_bytes(image)
 (out/'image.json').write_text(json.dumps(dict(optional_motor_open=4000,profile_version=1,id_a=10,rpm=600,hz=10000,initial_b_ctrl=0 if lane_a else 8,manual_b_mtp=int(not lane_a),manual_ab_mask=3 if dual else 0,mask=3 if dual else 1 if lane_a else 2,initial_a_ctrl=8 if lane_a or dual else 0,ctrl=24,voltage=[20,70],vbus_lpf_hz=100,vbus_trip_source="filtered",vbus_word11="raw_hi16_filtered_lo16",words=38,gain=['0xB4','0xB4','0x00'],rtt=addr,boot_size=len(boot),sha256=hashlib.sha256(image).hexdigest()),indent=2))
