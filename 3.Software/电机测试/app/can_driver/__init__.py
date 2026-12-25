"""Private copy of the bench WinUSB SDK. Automatic retransmission is enabled."""
from .frame import CanFrame as Frame
from .transport import Canable


class CanEventError(OSError):
    def __init__(self, frame):
        self.frame = frame
        super().__init__(f"0x{frame.can_id:X} {frame.data.hex()}")


class Bus(Canable):
    def recv(self, timeout=0.1):
        frame = super().recv(timeout)
        if frame and frame.is_error:
            raise CanEventError(frame)
        return frame


def open_can(*, bitrate, data_bitrate, sample_point, data_sample_point, one_shot, serial_number=None, recover=False):
    return Bus(serial_number=serial_number).open(bitrate, data_bitrate, sample_point*100, data_sample_point*100,
                      fd=True, one_shot=one_shot, recover=recover)
