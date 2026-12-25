"""GD32C103CB batch flash. No I/O until explicitly armed."""
import struct
import zlib
import time
import os
from pathlib import Path


BOOT, REQUEST, APP, STAGE = 0x08000000, 0x08001C00, 0x08002000, 0x08010000
DEVICE = 'GD32C103CB'

def driver():
    import winreg
    try:
        import pylink
    except ImportError as exc:
        raise RuntimeError('批量烧录需要安装 requirements-jlink.txt 中的依赖，CAN 功能不受影响') from exc
    paths = []
    try:
        with winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, r'SOFTWARE\SEGGER\J-Link') as key:
            paths.append(Path(winreg.QueryValueEx(key, 'InstallPath')[0]))
    except OSError:
        pass
    for base in [os.environ['ProgramFiles'], r'D:\Program Files']:
        paths.extend(sorted((Path(base)/'SEGGER').glob('JLink*'), reverse=True))
    for p in paths:
        dll = p/'JLink_x64.dll'
        if dll.is_file():
            return pylink.JLink(lib=pylink.library.Library(dllpath=str(dll)))
    raise RuntimeError('未找到 SEGGER J-Link 64 位驱动')

def attach(j, sn, speed):
    import pylink
    j.open(serial_no=sn)

    j.set_tif(pylink.enums.JLinkInterfaces.SWD)
    j.set_speed(speed)
    j.connect(DEVICE, speed=speed)

def read(j, addr, count):
    b = bytes(j.memory_read8(addr, count))
    if len(b) != count:
        raise IOError('SWD 读取不完整')
    return b

def identity(j):
    uid = read(j, 0x1FFFF7E8, 12)
    if len(set(uid)) == 1:
        raise IOError('UID 无效')
    return uid.hex().upper()

def check(j):
    cpu = j.memory_read32(0xE000ED00, 1)[0]
    size = j.memory_read16(0x1FFFF7E0, 1)[0]
    dbg = j.memory_read32(0xE0042000, 1)[0]
    return cpu,size,dbg

def images(boot,app):
    out = []
    for path, name, base, length in [(boot,'Boot',BOOT,REQUEST-BOOT),(app,'App',APP,STAGE-APP)]:
        data = Path(path).read_bytes()
        if not 49 <= len(data) <= length:
            raise ValueError(name+' 文件长度超出分区')
        stack,pc = struct.unpack_from('<II',data)
        if not (0x20000000 < stack <= 0x20008000 and stack%8 == 0 and
                pc&1 and base+9 <= pc < base+len(data)-39):
            raise ValueError(name+' 向量表或链接地址错误')
        if zlib.crc32(data[:-4]) != int.from_bytes(data[-4:],'little'):
            raise ValueError(name+' CRC32 错误，请选择打包后的 bin')
        if base == BOOT and data[544:560] != struct.pack('<4sIII',b'C3B1',REQUEST,STAGE,STAGE-APP):
            raise ValueError('Boot 分区与 C3 GD 不匹配')
        if base == APP and data[-12:-4] != b'C3APP001':
            raise ValueError('缺少 C3 App 标记')
        out.append((name,base,data))
    return out

def target(j,uid):
    cpu,size,dbg = check(j)
    if cpu & 0xfffffff0 != 0x410fc240 or size!=128 or dbg & 0xfff != 0x410:
        raise ValueError(f'芯片不符 {cpu:08X} / {size} KiB / {dbg:08X}')
    if identity(j)!=uid:
        raise IOError('目标发生变化')


def read_flash(j):
    return b''.join(read(j, BOOT+i, 4096) for i in range(0, 131072, 4096))


def disabled(j, uid):
    target(j, uid)
    if j.memory_read32(0x40012c44, 1)[0] & 0x8000:
        raise RuntimeError('PWM 主输出开启，拒绝烧录')


def program(j, uid, pair, report, folder):
    disabled(j, uid)
    before = read_flash(j)
    if before != read_flash(j):
        raise IOError('备份两次读取不一致')
    if before[REQUEST-BOOT:REQUEST-BOOT+16] != b'\xff'*16:
        raise RuntimeError('存在 IAP 请求，请先处理')
    part = folder / (uid+'_'+str(time.time_ns())+'.bin')
    with part.open('xb') as stream:
        stream.write(before)
        stream.flush()
        os.fsync(stream.fileno())
    if part.read_bytes() != before:
        raise IOError('备份校验失败')
    disabled(j, uid)
    j.reset(halt=True)
    if not j.halted():
        raise RuntimeError('无法暂停目标')
    expected = bytearray(before)
    # Keep Boot until App has been verified. Never erase the IAP request page.
    for name, addr, data in reversed(pair):
        disabled(j, uid)
        if not j.halted():
            raise RuntimeError('目标已恢复运行')
        block = data.ljust((REQUEST if addr == BOOT else STAGE)-addr, b'\xff')
        report('写入 '+name+'  ·  保持探针压紧')
        if j.flash(block, addr) < 0:
            raise IOError(name+' 写入失败')
        for i in range(0,len(block),4096):
            if read(j,addr+i,min(4096,len(block)-i)) != block[i:i+4096]:
                raise IOError(f'{name} 校验失败  0x{addr+i:08X}')
        expected[addr-BOOT:addr-BOOT+len(block)] = block
    report('校验 128 KiB  ·  保持探针压紧')
    disabled(j, uid)
    if read_flash(j) != expected:
        raise IOError('全片回读不一致')
    disabled(j, uid)
    j.reset(halt=True)
    if not j.halted():
        raise RuntimeError('写入已校验，复位暂停失败')


class Contact:
    """One attempt per stable contact, including failed attempts."""
    def __init__(self):
        self.last = None
        self.count = 0
        self.held = False

    def sample(self, uid):
        self.count = self.count+1 if uid == self.last else 1
        self.last = uid
        if self.count >= 3:
            if uid is None:
                self.held = False
            elif not self.held:
                self.held = True
                return True
        return False


def monitor(pair, stop, emit, record, folder):
    j = driver()
    contact = Contact()
    sn = None
    linked = False
    previous = None
    def say(msg):
        nonlocal previous
        if msg != previous:
            emit(msg)
            previous = msg
    try:
        while not stop.is_set():
            if not linked:
                ids = [dev.SerialNumber for dev in j.connected_emulators()]
                if sn is None and len(ids)==1:
                    sn = ids[0]
                if sn is None or sn not in ids:
                    say('请只连接一只 J-Link' if len(ids)>1 else f'等待 J-Link {sn or ""}')
                    stop.wait(.4)
                    continue
            try:
                if not linked:
                    attach(j,sn,1000)
                    linked = True
                uid = identity(j)
            except Exception as exc:
                linked = False
                j.close()
                if sn in [dev.SerialNumber for dev in j.connected_emulators()]:
                    contact.sample(None)
                    if not contact.held:
                        say(f'J-Link {sn}  ·  等待压下探针')
                stop.wait(.18)
                continue
            if contact.sample(uid) and not stop.is_set():
                say('备份  ·  '+uid)
                try:
                    record(sn, uid, '开始', '')
                    program(j, uid, pair, say, folder)
                except Exception as exc:
                    record(sn,uid,'失败',str(exc))
                    say('失败  ·  请抬起探针  ·  '+str(exc))
                else:
                    record(sn,uid,'成功','')
                    say('成功  ·  请抬起探针  ·  '+uid[:8])
            elif not contact.held:
                say(f'J-Link {sn}  ·  正在确认接触  ·  '+uid[:8])
            stop.wait(.15)
    finally:
        j.close()
