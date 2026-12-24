"""Build outside the production tree. Python 3.11+, GNU Arm, mingw32-make."""
from pathlib import Path
import subprocess,shutil,tempfile,sys,json,hashlib,zipfile
here=Path(__file__).resolve().parent
src=Path(sys.argv[1]).resolve() if len(sys.argv)>1 else here.parent
out=here.parents[1]/'3.Software/编码器校准工装'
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
 change(root/'gd/gd.mk',('-DGD_DRAG_ABC -DGD_KTH_ENABLE_A=1 -DGD_KTH_A_AXIS=8 -DGD_KTH_B_AXIS=8','-DGD_SCOPE_200 -DGD_DRAG_ABC -DGD_KTH_ENABLE_A=1 -DGD_KTH_A_AXIS=6 -DGD_KTH_B_AXIS=6'))
 change(app/'app/main.c',('static void main_task','#include "fixture.h"\nstatic void main_task'),
 ('        sys_can_tick(xTaskGetTickCount());','        fixture_poll();'),
 ('    com_can_init();',''),('        TASK(com_can_task,    can_stack,    2),',''),
 ('        TASK(sys_params_task, params_stack, 1),',''),('    static StackType_t can_stack[384];',''),('    static StackType_t params_stack[512];',''))
 change(app/'app/sys_params.c',('    if (state != COLD) return sys_fb.calibrated;','    state=IDLE; return false; // Fixture uses compile-time settings only.'))
 for name,target,args in [('c3_boot','gd',[]),('c3_app','gd_drag_abc',['ID_DRAG=1','DRAG_ABC=1'])]:
  subprocess.run(['mingw32-make','-s','-j6','-f','../gd/gd.mk','PYTHON='+sys.executable,*args],cwd=root/name,check=True)
  file=root/name/'build'/target/('gd_boot.bin' if not args else target+'.bin')
  if not args:boot=file.read_bytes()
  else:image=boot.ljust(8192,b'\xff')+file.read_bytes()
 syms=subprocess.check_output(['arm-none-eabi-nm',file.with_suffix('.elf')],text=True)
 addr=next(int(s.split()[0],16) for s in syms.splitlines() if s.endswith(' _SEGGER_RTT'))
 (out/'fixture.bin').write_bytes(image)
 (out/'image.json').write_text(json.dumps(dict(id_a=10,rpm=150,gain=['0xA7','0xB4','0x00'],rtt=addr,boot_size=len(boot),sha256=hashlib.sha256(image).hexdigest()),indent=2))
