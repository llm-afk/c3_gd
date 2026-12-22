"""Synthetic USB packets only. The adapter is never enumerated or opened."""
from collections import deque
from struct import pack
import unittest
from unittest.mock import patch

from app.can_driver import Bus, CanEventError
from app.can_driver.transport import Canable, DLC_LENGTHS, UsbFrameError, decode_usb
from app.communication.protocol import feedback


PDO = pack("<fffhhI", .25, -.5, 1., -32768, 203, 0x80000001)


def packet(data=PDO, *, echo=0xFFFFFFFF, cid=0x191, flags=6, channel=0, dlc=None):
    if dlc is None:
        dlc = DLC_LENGTHS.index(len(data))
    return pack("<IIBBBB", echo, cid, dlc, channel, flags, 0) + data.ljust(64 if flags & 2 else 8, b"\0")


class ScriptedInput:
    input = 0x81

    def __init__(self, reads):
        self.reads = deque(reads)
        self.polls = 0

    def transfer(self, pipe, *, timeout):
        assert pipe == self.input and timeout == 0
        self.polls += 1
        if self.reads:
            self.last_read_ns, chunk = self.reads.popleft()
            return chunk


def receiver(*reads, cls=Canable):
    bus = cls()
    bus._usb = ScriptedInput(reads)
    bus._started = True
    return bus


class ReceiveTests(unittest.TestCase):
    def test_standalone_codec_all_payload_lengths(self):
        for flags, sizes in ((0, range(9)), (6, DLC_LENGTHS)):
            for size in sizes:
                data = bytes(range(size))
                raw = bytearray(packet(data, cid=0x80012345, flags=flags))
                frame = decode_usb(raw)
                raw[:] = b""
                self.assertEqual(frame.data, data)
                self.assertIsInstance(frame.data, bytes)
                self.assertEqual((frame.can_id, frame.is_extended), (0x12345, True))
                self.assertEqual((frame.is_fd, frame.brs), (bool(flags), bool(flags)))
                self.assertIsNone(frame.sequence)
                self.assertIsNone(frame.timestamp_ns)
        self.assertIsNone(decode_usb(packet(echo=1)))

    def test_partial_frame_uses_timestamp_of_completing_read(self):
        raw = packet()
        for split in range(1, len(raw)):
            bus = receiver((11, raw[:split]), (22, raw[split:]))
            self.assertIsNone(bus.recv(0))
            self.assertEqual(bus.status["received_frames"], 0)
            frame = bus.recv(0)
            self.assertEqual((frame.timestamp_ns, frame.sequence, frame.data), (22, 1, PDO))
            self.assertEqual(bus._usb.polls, 2)

    def test_mixed_chunk_echo_and_partial_tail(self):
        first = packet(echo=22) + packet() + packet(b"ok", flags=0, cid=0x40000123)
        second = packet(PDO[:16])
        bus = receiver((55, first + second[:8]), (77, second[8:]))
        a, b = bus.recv(0), bus.recv(0)
        self.assertEqual(bus._usb.polls, 1)
        self.assertEqual((a.timestamp_ns, a.sequence), (55, 1))
        self.assertEqual((b.timestamp_ns, b.sequence, b.data, b.is_remote), (55, 2, b"ok", True))
        c = bus.recv(0)
        self.assertEqual((c.timestamp_ns, c.sequence, c.data), (77, 3, PDO[:16]))
        self.assertEqual(a.data, PDO)
        self.assertIsNone(bus.recv(0))

    def test_echo_alone_respects_single_poll_and_missing_timestamp_fallback(self):
        bus = receiver((1, packet(echo=1)), (None, packet()))
        self.assertIsNone(bus.recv(0))
        self.assertEqual(bus._usb.polls, 1)
        with patch("app.can_driver.transport.time.perf_counter_ns", return_value=123):
            frame = bus.recv(0)
        self.assertEqual((frame.timestamp_ns, frame.sequence), (123, 1))

    def test_validation_precedes_overflow_and_echo_preserving_next_packet(self):
        malformed = packet(echo=2, channel=3, dlc=17, flags=7)
        overflow = packet(echo=2, flags=7)
        bus = receiver((99, malformed + overflow + packet()))
        with self.assertRaises(UsbFrameError) as caught:
            bus.recv(0)
        error = caught.exception
        self.assertEqual((error.length, error.channel, error.dlc, error.flags), (76, 3, 17, 7))
        with self.assertRaisesRegex(OSError, "receive overflow"):
            bus.recv(0)
        self.assertEqual(bus.status["received_frames"], 0)
        frame = bus.recv(0)
        self.assertEqual((frame.timestamp_ns, frame.sequence, frame.data), (99, 1, PDO))
        self.assertEqual(bus._usb.polls, 1)
        self.assertEqual(error.packet, malformed)

    def test_short_header_and_wrong_size_keep_exact_evidence(self):
        for data in (b"", packet()[:11], packet()[:-1], packet()+b"x", packet(b"", flags=0, dlc=9)):
            with self.assertRaises(UsbFrameError) as caught:
                decode_usb(data)
            self.assertEqual(caught.exception.packet, data)

    def test_error_frame_is_numbered_before_bus_raises(self):
        bus = receiver((9, packet(b"err", flags=0, cid=0x20000040) + packet()), cls=Bus)
        with self.assertRaises(CanEventError) as caught:
            bus.recv(0)
        frame = caught.exception.frame
        self.assertEqual((frame.can_id, frame.data, frame.sequence, frame.timestamp_ns), (0x40, b"err", 1, 9))
        self.assertEqual(bus.recv(0).sequence, 2)

    def test_pdo_width_mask_and_nonfinite(self):
        values = (.25, -.5, 1., -3276.8, 20.3)
        self.assertEqual(feedback(PDO[:16]), (*values, -1))
        for mask in (0, 0x80000001, 0xFFFFFFFF):
            self.assertEqual(feedback(PDO[:16] + pack("<I", mask)), (*values, mask))
        for length in (0, 8, 15, 17, 19, 21, 24):
            self.assertIsNone(feedback(bytes(length)))
        for data in (PDO, PDO[:16]):
            for offset in (0, 4, 8):
                for invalid in (float("nan"), float("inf"), float("-inf")):
                    self.assertIsNone(feedback(data[:offset] + pack("<f", invalid) + data[offset+4:]))


if __name__ == "__main__":
    unittest.main()
