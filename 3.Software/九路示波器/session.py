"""GD32C103CB. Only the explicit hardware paths open a probe."""
import os,json,time,hashlib,struct
from pathlib import Path

HERE=Path(__file__).resolve().parent
SHA=lambda x:hashlib.sha256(x).hexdigest()

SIZE=131072
BASE=0x08000000
FLASH_KHZ=1000
RTT_KHZ=15000
def check(ok,msg):
    if not ok:raise RuntimeError(msg)
def sync_write(file,data):
    with file.open('xb') as out:
        out.write(data);out.flush();os.fsync(out.fileno())
    check(file.read_bytes()==data,'文件回读失败')
def dump(p,j):
    return b''.join(p.read(j,BASE+i,4096) for i in range(0,SIZE,4096))
def idle(j):
    check(not j.memory_read32(0x40012c44,1)[0]&0xc000,'主输出或自动输出已启用，禁止操作')
def halt(p,j,uid):
    p.target(j,uid)
    idle(j)
    if not j.halted():j.halt()
    check(j.halted(),'暂停失败')
    idle(j)
def write(p,j,uid,data):
    j.set_speed(FLASH_KHZ)
    p.target(j,uid)
    check(j.halted() and len(data)==SIZE,'目标状态异常')
    idle(j)
    check(j.flash(data,BASE)>=0,'Flash 写入失败')
    p.target(j,uid)
    check(j.halted() and dump(p,j)==data,'128 KiB 校验失败')
class PendingRestore(RuntimeError):
    def __init__(self,folder,uid):
        self.folder,self.uid=folder,uid
        super().__init__('检测到本板未完成的恢复任务')

def restore(p,j,path,say):
    meta=json.loads((path/'backup.json').read_text())
    uid=meta['uid']
    old=(path/'original.bin').read_bytes()
    check(len(old)==SIZE and SHA(old)==meta['sha256'],'备份损坏')
    marker=path/'restore.required'
    if marker.exists():check(marker.read_text().strip()==uid,'备份板号不一致')
    j.set_speed(FLASH_KHZ)
    halt(p,j,uid)
    say('正在恢复原始 Flash，保持连接 · 1 MHz')
    current=dump(p,j)
    check(len(current)==SIZE and current==dump(p,j),'主 Flash 两次读取不一致')
    if current!=old:
        capture=path/('before-recovery-'+SHA(current)+'.bin')
        if not capture.exists():sync_write(capture,current)
        check(capture.read_bytes()==current,'恢复前快照校验失败')
        write(p,j,uid,old)
    else:say('主 Flash 已与备份一致，跳过擦写')
    j.reset(halt=True)
    check(j.halted() and dump(p,j)==old,'复位校验失败')
    idle(j)
    (path/'restored.ok').write_text(SHA(old))
    say('128 KiB 已恢复并复核，复位暂停，按现场规程重新上电')
