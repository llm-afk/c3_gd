"""C3 CAN FD payloads. No transport, UI or state machine dependencies."""
import math
import struct

FAULT_QUERY = bytes.fromhex("40 17 21 00 00 00 00 00")
FAULT_HEADER = bytes.fromhex("43 17 21 00")
TARGET = struct.Struct("<fffHH")
FEEDBACK = struct.Struct("<fffhh")
_FEEDBACK_WITH_FAULTS = struct.Struct("<fffhhI")
ACK = bytes.fromhex("60 02 20 00 00 00 00 00")


def target_bytes(values):
    p, v, t, kp, kd = values
    return TARGET.pack(p, v, t, round(kp * 100), round(kd * 100))


def feedback(data):
    if len(data) == _FEEDBACK_WITH_FAULTS.size:
        p, v, t, motor, board, mask = _FEEDBACK_WITH_FAULTS.unpack_from(data)
    elif len(data) == FEEDBACK.size:
        p, v, t, motor, board = FEEDBACK.unpack_from(data)
        mask = -1
    else:
        return None
    if not (math.isfinite(p) and math.isfinite(v) and math.isfinite(t)):
        return None
    return p, v, t, motor / 10, board / 10, mask


def command_bytes(action):
    return bytes((0x2B, 2, 0x20, 0, action, 0, 0, 0))


def is_control_response(data):
    return len(data) == 8 and data[1:4] == ACK[1:4] and data[0] in (0x60, 0x80)
