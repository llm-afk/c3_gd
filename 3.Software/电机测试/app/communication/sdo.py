"""C3 expedited SDO. Metadata follows app/od_table.c, subindex zero only."""
from dataclasses import dataclass
from math import isfinite
import struct

_TYPES = {k: struct.Struct("<" + f) for k, f in
          (("uint8", "B"), ("uint16", "H"), ("uint32", "I"), ("float32", "f"))}
_READ_ACK = {1: 0x4F, 2: 0x4B, 4: 0x43}
_WRITE = {1: 0x2F, 2: 0x2B, 4: 0x23}


@dataclass(frozen=True)
class Entry:
    index: int
    name: str
    kind: str
    unit: str
    writable: bool = False

    @property
    def size(self):
        return _TYPES[self.kind].size


# Match the readable entries of C3 ODList in index order. Types stay on the wire.
# Permissions describe the firmware, not a client-side write filter.
ENTRIES = {e.index: e for e in (
    # MC 兼容占位，恒为 0。C3 真实故障使用 0x2117、0x2504、0x2505 和 MIT 反馈。
    Entry(0x2000, "MC 错误码", "uint16", ""),
    Entry(0x2002, "控制字", "uint16", "", True),
    Entry(0x2040, "nodeid", "uint8", "", True),
    Entry(0x2100, "状态字", "uint16", ""),
    Entry(0x2101, "标零状态", "uint8", ""),
    Entry(0x2102, "校准状态", "uint8", ""),
    Entry(0x2103, "辨识状态", "uint8", ""),
    Entry(0x2104, "参数保存与状态", "uint8", "", True),
    Entry(0x2105, "系统阶段", "uint8", ""),
    Entry(0x2110, "轴状态与任务", "uint32", ""),
    Entry(0x2111, "动作与执行结果", "uint32", ""),
    Entry(0x2113, "母线电压", "float32", "V"),
    Entry(0x2114, "Iq 指令", "float32", "A"),
    Entry(0x2115, "Iq 实测", "float32", "A"),
    Entry(0x2116, "峰值相电流", "float32", "A"),
    Entry(0x2117, "主故障码", "uint32", ""),
    Entry(0x2118, "辨识相电阻", "float32", "Ω"),
    Entry(0x2119, "辨识电感 Ld", "float32", "H"),
    Entry(0x211A, "辨识电感 Lq", "float32", "H"),
    Entry(0x211B, "辨识磁链", "float32", "Wb"),
    Entry(0x211C, "校准零点与方向", "uint32", ""),
    Entry(0x211D, "标零结果", "uint32", ""),
    Entry(0x211E, "控制字生效回执", "uint32", ""),
    Entry(0x211F, "编码器数据有效位", "uint32", ""),
    Entry(0x2120, "A/B 原码", "uint32", ""),
    Entry(0x2121, "C 原码", "uint32", ""),
    Entry(0x2200, "峰值电流", "float32", "A", True),
    Entry(0x2201, "调制比", "float32", "", True),
    Entry(0x2202, "Id 环带宽", "float32", "Hz", True),
    Entry(0x2203, "Iq 环带宽", "float32", "Hz", True),
    Entry(0x2204, "PWM 延迟", "float32", "s", True),
    Entry(0x2205, "MIT 峰值扭矩", "float32", "N·m", True),
    Entry(0x2206, "正方向（MIT 与反馈）", "uint8", "", True),
    Entry(0x2207, "死区补偿时间", "float32", "ns", True),
    Entry(0x2208, "死区补偿开关", "uint8", "", True),
    Entry(0x2210, "D/Q 电流低通", "float32", "Hz", True),
    Entry(0x2211, "母线电压低通", "float32", "Hz", True),
    Entry(0x2212, "电机温度低通", "float32", "Hz", True),
    Entry(0x2213, "驱动温度低通", "float32", "Hz", True),
    Entry(0x2220, "校准电流", "float32", "A", True),
    Entry(0x2226, "校准种类", "uint8", "", True),
    Entry(0x2230, "辨识电流", "float32", "A", True),
    Entry(0x2250, "极对数", "uint16", "", True),
    Entry(0x2251, "减速比", "float32", "", True),
    Entry(0x2252, "速度 PLL 带宽", "float32", "Hz", True),
    Entry(0x2253, "输出端齿数", "uint16", "", True),
    Entry(0x2254, "C 轴齿数", "uint16", "", True),
    Entry(0x2255, "主编码器反向", "uint8", "", True),
    Entry(0x2256, "副编码器反向", "uint8", "", True),
    Entry(0x2257, "主编码器零点", "uint16", "码", True),
    Entry(0x2258, "副编码器零点", "uint16", "码", True),
    Entry(0x2259, "电角度零点", "uint16", "码", True),
    Entry(0x225A, "二阶正弦补偿", "float32", "码", True),
    Entry(0x225B, "二阶余弦补偿", "float32", "码", True),
    Entry(0x2260, "最小电流", "float32", "A", True),
    Entry(0x2261, "最小电流阶跃", "float32", "A", True),
    Entry(0x2262, "参考绕组电阻", "float32", "Ω", True),
    Entry(0x2263, "参考绕组温度", "float32", "°C", True),
    Entry(0x2264, "单相串联电阻", "float32", "Ω", True),
    Entry(0x2270, "电机过温阈值", "float32", "°C", True),
    Entry(0x2271, "驱动器过温阈值", "float32", "°C", True),
    Entry(0x2272, "绕组估温保护阈值", "float32", "°C", True),
    Entry(0x2273, "过温恢复比例", "float32", "%", True),
    Entry(0x2279, "母线欠压阈值", "float32", "V", True),
    Entry(0x227A, "母线过压阈值", "float32", "V", True),
    Entry(0x2300, "相电阻 Rs", "float32", "Ω", True),
    Entry(0x2301, "d 轴电感 Ld", "float32", "H", True),
    Entry(0x2302, "q 轴电感 Lq", "float32", "H", True),
    Entry(0x2303, "永磁磁链", "float32", "Wb", True),
    Entry(0x2504, "当前故障位图", "uint32", ""),
    Entry(0x2505, "锁存故障位图", "uint32", ""),
    Entry(0x2506, "已加载参数组", "uint32", ""),
    Entry(0x2507, "存储失败参数组", "uint32", ""),
    Entry(0x2508, "参考力矩常数 Kt", "float32", "N·m/A"),
    Entry(0x2532, "在线等效相电阻", "float32", "Ω"),
    Entry(0x2533, "绕组估计温度", "float32", "°C"),
)}


# The table and batch reader share one ordered view of the full wire dictionary.
_PANEL = (
    0x2040,
    0x2200, 0x2201, 0x2202, 0x2203, 0x2204, 0x2205, 0x2206, 0x2207, 0x2208,
    0x2210, 0x2211, 0x2212, 0x2213,
    0x2220, 0x2226, 0x2230,
    0x2250, 0x2251, 0x2252, 0x2253, 0x2254,
    0x2270, 0x2271, 0x2279, 0x227A,
    0x2300, 0x2301, 0x2302, 0x2303,
)
VISIBLE = {i: ENTRIES[i] for i in _PANEL}


def _entry(index):
    if index not in ENTRIES:
        raise ValueError("未知 SDO 索引")
    return ENTRIES[index]


def read_request(index):
    _entry(index)
    return struct.pack("<BHB4x", 0x40, index, 0)


def write_request(index, value):
    entry = _entry(index)
    try:
        raw = _TYPES[entry.kind].pack(value)
    except (struct.error, OverflowError, TypeError) as exc:
        raise ValueError("数值超出范围或格式不正确") from exc
    if entry.kind == "float32":
        encoded = _TYPES[entry.kind].unpack(raw)[0]
        if not isfinite(encoded) or (value and not encoded):
            raise ValueError("数值超出设备可表示的范围")
    return struct.pack("<BHB4s", _WRITE[entry.size], index, 0, raw)


def index_of(request):
    return int.from_bytes(request[1:3], "little")


def validate_request(request):
    if not isinstance(request, bytes) or len(request) != 8 or request[3]:
        raise ValueError("SDO 请求格式错误")
    index = index_of(request)
    if request[0] == 0x40:
        expected = read_request(index)
    else:
        codec = _TYPES[_entry(index).kind]
        expected = write_request(index, codec.unpack_from(request, 4)[0])
    if request != expected:
        raise ValueError("SDO 请求类型或长度错误")


def matches(request, reply):
    if len(reply) != 8 or reply[1:4] != request[1:4]:
        return False
    ack = _READ_ACK[_entry(index_of(request)).size] if request[0] == 0x40 else 0x60
    return reply[0] in (ack, 0x80)


class Rejected(ValueError):
    """C3 returns no abort reason with 0x80."""


def decode_response(request, reply):
    validate_request(request)
    if not matches(request, reply):
        raise ValueError("SDO 应答与请求不匹配")
    if reply[0] == 0x80:
        raise Rejected("驱动器拒绝请求")
    if reply[0] == 0x60:
        if any(reply[4:]):
            raise ValueError("写入应答格式错误")
        return True
    codec = _TYPES[_entry(index_of(request)).kind]
    value = codec.unpack_from(reply, 4)[0]
    if not isfinite(value):
        raise ValueError("设备返回无效数值")
    return value
