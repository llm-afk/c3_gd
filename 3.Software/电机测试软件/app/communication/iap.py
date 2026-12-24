"""One C3 IAP transaction, driven by the existing CAN worker."""
import struct
import zlib
from dataclasses import dataclass
from app.can_driver import Frame

CAPACITY = 168 * 1024
BLOCK = 56
HEADER = struct.Struct("<BHBI")
TAG = 0x1F50


def validate(image):
    if not 49 <= len(image) <= CAPACITY or image[-12:-4] != b"C3APP001":
        raise ValueError("请选择完整的 C3 App .bin 固件")
    stack, reset = struct.unpack_from("<II", image)
    # Same IAP protocol, distinct App vectors. Device verifies its own layout.
    layouts = ((0x08016000, 0x20030000, CAPACITY), (0x08002000, 0x20008000, 56 * 1024))
    if stack & 7 or not reset & 1 or not any(
            0x20000000 < stack <= ram and len(image) <= capacity
            and 8 <= (reset & ~1) - base <= len(image) - 41
            for base, ram, capacity in layouts):
        raise ValueError("固件启动地址与 C3 App 不符")
    crc, = struct.unpack_from("<I", image, len(image)-4)
    if zlib.crc32(image[:-4]) != crc:
        raise ValueError("固件 CRC32 校验失败")
    return crc


@dataclass(frozen=True)
class Upgrade:
    node: int
    image: bytes


class Transfer:
    def __init__(self, job):
        self.node, self.image = job.node, job.image
        self.crc = validate(self.image)
        self.offset = 0
        self.cmd = 1
        self.deadline = 0
        self.percent = 0
        self.done = False

    def request(self, now):
        self.deadline = now + 1.5
        code = (0x40, 0x23, 0xc3, 0x23)[self.cmd]
        value = (0, len(self.image), self.offset, self.crc)[self.cmd]
        data = HEADER.pack(code, TAG, self.cmd, value)
        if self.cmd == 2:
            data += self.image[self.offset:self.offset+BLOCK].ljust(BLOCK, b"\xff")
        return Frame(0x680 + self.node, data)

    def accept(self, frame):
        if not self.deadline or self.done or not frame.is_fd or frame.is_extended or frame.is_remote or frame.is_error:
            return
        d = frame.data
        if frame.can_id != 0x500 + self.node or len(d) != 8:
            return
        code, tag, cmd, count = HEADER.unpack(d)
        if tag != TAG or cmd != self.cmd:
            return
        if code != 0x60:
            if cmd == 1:
                raise ValueError("驱动器拒绝升级，请确认已失能或静止且无负载，并核对供电和 Boot")
            raise ValueError("驱动器拒绝升级或校验失败，请检查 Boot 和设备状态")
        expected = min(self.offset + BLOCK, len(self.image)) if cmd == 2 else self.offset
        if count != expected:
            raise ValueError("设备确认的写入偏移不一致，传输已停止")
        self.offset = count
        self.done = cmd == 3
        self.percent = 100 if self.done else min(99, count * 100 // len(self.image))
        self.cmd = 3 if count == len(self.image) else 2
        self.deadline = 0

    def timeout(self):
        if self.cmd == 1:
            return "未收到 IAP 应答，请确认固件支持升级"
        if self.cmd == 3:
            return "提交应答超时，结果未知，请核查设备状态"
        return "传输超时，未提交。请等待设备退出升级后重试"


class McTransfer(Transfer):
    """MC stop-and-wait transport. Data ACKs have no offset, never retry a block."""
    START = b"\xdd" * 4
    END = b"\xff" * 4

    def request(self, now):
        self.deadline = now + 1.5
        if self.cmd == 1:
            payload = self.START
        elif self.cmd == 2:
            payload = self.image[self.offset:self.offset+8].ljust(8, b"\xff")
        else:
            payload = self.END
        return Frame(0x680 + self.node, payload)

    def accept(self, frame):
        if (not self.deadline or self.done or frame.can_id != 0x680 + self.node
                or not frame.is_fd or frame.is_extended or frame.is_remote or frame.is_error):
            return
        if frame.data == bytes(4):
            raise ValueError("驱动器拒绝升级或校验失败")
        if frame.data != (self.START, b"", self.END)[self.cmd-1]:
            return
        self.deadline = 0
        if self.cmd == 1:
            self.cmd = 2
        elif self.cmd == 2:
            self.offset = min(len(self.image), self.offset + 8)
            self.percent = min(99, self.offset * 100 // len(self.image))
            if self.offset == len(self.image):
                self.cmd = 3
        else:
            self.done = True
            self.percent = 100


class InstallCheck:
    """Poll read-only IAP fields while Boot installs the committed image."""
    percent = 99
    done = False

    def __init__(self, upload, now):
        self.node = upload.node
        self.expected = (0, len(upload.image), upload.crc)
        self.field = 0
        self.next_query = now + .65
        self.expires = now + 15
        self.pending = False

    def request(self, now):
        self.next_query = now + .25
        self.pending = True
        return Frame(0x680 + self.node, HEADER.pack(0x40, TAG, self.field, 0))

    def accept(self, frame):
        if (not self.pending or frame.can_id != 0x500 + self.node or len(frame.data) != 8
                or not frame.is_fd or frame.is_extended or frame.is_remote or frame.is_error):
            return
        code, tag, field, value = HEADER.unpack(frame.data)
        if (code, tag, field) != (0x43, TAG, self.field):
            return
        self.pending = False
        if field == 0 and value:
            return
        if value != self.expected[field]:
            raise ValueError("运行固件与所选文件不一致")
        self.field += 1
        self.next_query = 0
        if self.field == len(self.expected):
            self.done = True
            self.percent = 100
