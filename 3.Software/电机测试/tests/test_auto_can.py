import unittest
from unittest.mock import Mock
from app.communication.link import Bus, Frame, FAULT_HEADER, TIMINGS, StopFlag, detect


class AutoTest(unittest.TestCase):
    def test_fallback_and_recheck(self):
        attempts = []
        def factory(**kw):
            self.assertTrue(kw["one_shot"])
            timing = tuple(kw[k] for k in ("bitrate", "data_bitrate", "sample_point", "data_sample_point"))
            bus = Mock(spec=Bus)
            attempts.append((timing, bus))
            rx = []
            def read(frame):
                if timing == TIMINGS[1] and frame.can_id == 0x607:
                    rx.append(Frame(0x587, FAULT_HEADER + bytes(4)))
            bus.send.side_effect = read
            bus.recv.side_effect = lambda timeout: rx.pop() if rx else None
            return bus
        bus, nodes, chosen = detect(factory, StopFlag())
        self.assertEqual([x[0] for x in attempts], list(TIMINGS[:2]))
        self.assertEqual((nodes,chosen), ([7],TIMINGS[1]))
        attempts[0][1].close.assert_called_once()
        bus.reconnect.assert_called_once_with(one_shot=False)
        self.assertEqual(bus.send.call_count,127+4+1)
