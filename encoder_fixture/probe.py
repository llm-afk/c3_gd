import struct, zlib, time, winreg, os
from pathlib import Path
import pylink

BOOT, REQUEST, APP, STAGE = 0x08000000, 0x08001C00, 0x08002000, 0x08010000
DEVICE = 'GD32C103CB'

def driver():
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
