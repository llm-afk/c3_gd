"""Deterministic checks for channels and plot state, no Qt or USB."""
import unittest
from struct import pack

import numpy as np

from app.communication.channels import LatestTarget, SampleRing
from app.communication.drive_status import fault_labels
from app.communication.protocol import feedback
from app.ui.timeline import CAP, Timeline


def sample(i):
    return (float(i), i, 0, 0, 0, -i, 0, 33.2, -3276.8, 0x80001001)


class Channels(unittest.TestCase):
    def test_replace_all_five(self):
        target = LatestTarget()
        self.assertIsNone(target.take())
        for i in range(20_000):
            last = (i, -i, i/4, i/8, i/16)
            self.assertTrue(target.write(last))
        with target._guard:
            self.assertIsNone(target.take())
        self.assertEqual(target.take(), last)
        self.assertIsNone(target.take())

    def test_enable_and_target_order(self):
        slot = LatestTarget()
        first, second, third = ((i,0,0,0,0) for i in (1,2,3))
        slot.write(first)
        with slot._guard:
            self.assertFalse(slot.write(second))
            button = slot.latest
            self.assertEqual(slot.take(button), second)
        self.assertIsNone(slot.take())  # the first target must never come back
        self.assertTrue(slot.flush())
        self.assertIsNone(slot.take())
        slot.write(third)
        self.assertEqual(slot.take(button), third)
        self.assertIsNone(slot.take(button))

    def test_history_and_overrun(self):
        ring = SampleRing(8)
        with ring._guard:
            self.assertIsNone(ring.read())
            self.assertFalse(ring.publish([sample(0)]))
        for start, size in [(0, 5), (5, 4), (9, 8), (17, 13)]:
            batch = [sample(i) for i in range(start, start+size)]
            self.assertTrue(ring.publish(batch))
            rows = ring.read()
            np.testing.assert_array_equal(rows, batch[-8:])
            self.assertIsNone(ring.read())
        self.assertEqual(ring.overwritten, 5)
        self.assertEqual(ring.consumed, 30)
        ring.publish([sample(42)])
        self.assertEqual(rows[-1, 0], 29)

    def test_exact_live_window_and_pause(self):
        clock = Timeline()
        data = np.zeros((CAP, 10))
        data[:, 1] = np.arange(CAP)
        clock.append(data[:10000])
        for n in (1, 20, 21979, 1, 156, CAP):
            clock.append(data[:n])
            view = clock.visible()
            self.assertEqual(len(view[0]), 10000)
            self.assertFalse(view[1].flags.writeable)
            self.assertEqual(view[1][-1, 0], n-1)
            clock.toggle_pause()
            self.assertIs(clock.visible(), view)
            clock.append(data)
            self.assertEqual(clock.visible()[1][-1, 0], n-1)
            clock.toggle_pause()
            self.assertEqual(clock.visible()[1][-1, 0], CAP-1)
        clock.reset()
        self.assertEqual(len(clock.visible()[0]), 0)

    def test_time_block_reuse_and_rollover(self):
        clock = Timeline()
        data = np.zeros((CAP, 10))
        clock.append(data[:10001])
        first = clock.visible()
        clock.append(data[:20])
        self.assertTrue(np.shares_memory(first[0], clock.visible()[0]))
        for _ in range(4):
            clock.append(data)
            t, _ = clock.visible()
            np.testing.assert_array_equal(t, np.arange(clock.count-10000, clock.count)/1000)
        np.testing.assert_array_equal(first[0], np.arange(1, 10001)/1000)

    def test_masks_and_temperature_sentinel(self):
        msg = pack("<fffhh", .25, -.5, 1., -32768, 263)
        self.assertEqual(feedback(msg)[3:], (-3276.8, 26.3, -1))
        self.assertEqual(fault_labels(-1, 12), ["12   编码器未校准"])
        self.assertEqual(fault_labels(0, 12), [])
        self.assertEqual(fault_labels(0x38402, None), ["01/15/16/17   功率输出异常", "10   硬件刹车 BREAK"])
        self.assertEqual(fault_labels(0x80001000, 1), ["12   编码器未校准", "31   未知故障"])
        for index in (0, 4, 8):
            self.assertIsNone(feedback(msg[:index] + pack("<f", float("nan")) + msg[index+4:]))


if __name__ == "__main__":
    unittest.main()
