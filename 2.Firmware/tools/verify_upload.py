"""Offline App transfer fixture for verify_c3.py."""
import struct
import zlib

BOOT_MAGIC = 0x31423343
INDEX = 0x1F50
BLOCK = 56
CAPACITY = 168 * 1024


def check_image(data):
    if not 49 <= len(data) <= CAPACITY:
        raise ValueError("固件包长度超出 App 分区范围")
    if data[-12:-4] != b"C3APP001":
        raise ValueError("请选择带 C3APP001 标记的 App 包")
    stack, reset = struct.unpack_from("<II", data)
    if not (0x20000000 < stack <= 0x20030000 and not stack & 7):
        raise ValueError("初始栈顶地址无效")
    if not (reset & 1 and 8 <= (reset & ~1) - 0x08016000 <= len(data)-41):
        raise ValueError("复位地址不在 C3 App 代码区内")
    crc, = struct.unpack_from("<I", data, len(data)-4)
    if zlib.crc32(data[:-4]) != crc:
        raise ValueError("固件 CRC32 不匹配")
    return crc


class Upload:
    def __init__(self, image):
        self.image = bytes(image)
        self.crc = check_image(self.image)
        self.offset = 0
        self.cancel = False
        self.command = 0
        self.deadline = 0
        self.result = ""
        self.committed = False

    def send(self, bus, now):
        if self.cancel:
            if not self.command:
                self.result = "已取消，未发送"
                return
            cs, self.command, value = 0x2f, 4, 1
        elif not self.command:
            cs, self.command, value = 0x23, 1, len(self.image)
        elif self.offset < len(self.image):
            cs, self.command, value = 0xc3, 2, self.offset
        else:
            cs, self.command, value = 0x23, 3, self.crc
        payload = struct.pack("<BHBI", cs, INDEX, self.command, value)
        if self.command == 2:
            payload += self.image[self.offset:self.offset+BLOCK].ljust(BLOCK, b"\xff")
        bus.answer = None
        bus.start_iap(payload)
        self.deadline = now + 1.5

    def step(self, bus, now):
        if self.result:
            return
        if self.deadline:
            reply = bus.answer
            if not reply or len(reply) != 8 or reply[1:4] != struct.pack("<HB", INDEX, self.command):
                if now >= self.deadline:
                    self.result = "应答超时，结果未知。请重新读取设备状态"
                return
            if reply[0] != 0x60:
                self.result = "设备拒绝或写入失败，请重新读取状态"
                return
            count, = struct.unpack_from("<I", reply, 4)
            expected = min(len(self.image), self.offset + BLOCK) if self.command == 2 else self.offset
            if count != expected:
                self.result = "设备确认的字节数不一致，传输已停止。请重新读取状态"
                return
            self.offset = count
            if self.command == 3:
                self.committed = True
                self.result = "设备已校验并提交，保持失能。重启后请核对 App 长度和 CRC32"
                return
            if self.command == 4:
                self.result = "已取消，本次暂存不会生效"
                return
        self.send(bus, now)
