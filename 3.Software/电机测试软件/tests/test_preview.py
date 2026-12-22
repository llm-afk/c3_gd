"""Offline preview regression against the original whole-window formulas."""
import unittest
from unittest.mock import patch

import numpy as np

from app.ui.preview import (
    BLOCK_ROWS, EXAMPLES, RTT_EXAMPLES, channel_selection, sample_times, synthesize,
)


def reference(t, indices, hss):
    phase = t*5.6 + np.sin(t*2.45)*.38
    if hss:
        envelope = 2.4 + .7*np.sin(t*1.9)
        curves = [envelope*np.sin(phase*(1+i//3*.17) - i*2*np.pi/3) for i in indices]
    else:
        signals = [
            2.5*np.tanh(5*np.sin(phase*.52)),
            2.43*np.tanh(5*np.sin(phase*.52-.15)) + .08*np.sin(t*52),
            .18*np.cos(phase*1.3) + .045*np.sin(t*64),
        ]
        curves = [signals[i] for i in indices]
    return np.column_stack([t, *curves])


class PreviewTests(unittest.TestCase):
    def test_block_boundaries_and_sample_identity(self):
        for hss, indices in ((True, [19, 7, 0, 12, 4]), (False, [2, 0, 1])):
            hz = 20_000 if hss else 1000
            first = 123_456_789
            end = first + 2 * BLOCK_ROWS + 1
            offset = 10. + 1/500
            expected = reference(offset + np.arange(first, end)/hz, indices, hss)
            blocks = [synthesize(t, indices, hss) for t in sample_times(first, end, hz, offset)]
            self.assertEqual([len(rows) for rows in blocks], [BLOCK_ROWS, BLOCK_ROWS, 1])
            self.assertTrue(all(rows.flags.f_contiguous for rows in blocks))
            np.testing.assert_array_equal(np.vstack(blocks), expected)

    def test_rtt_only_evaluates_requested_curves(self):
        t = np.arange(50)/1000
        with patch.object(np, "tanh", side_effect=AssertionError("unexpected Iq")):
            actual = synthesize(t, [2], False)
        np.testing.assert_array_equal(actual, reference(t, [2], False))
        with patch.object(np, "cos", side_effect=AssertionError("unexpected Id")):
            actual = synthesize(t, [1, 0], False)
        np.testing.assert_array_equal(actual, reference(t, [1, 0], False))

    def test_channel_change_keeps_original_indices_and_widths(self):
        names = [EXAMPLES[i][0] for i in (4, 6, 0)]
        self.assertEqual(channel_selection(EXAMPLES, names), ([4, 6, 0], 10))
        self.assertEqual(channel_selection(EXAMPLES, names[::2]), ([4, 0], 6))
        self.assertEqual(channel_selection(RTT_EXAMPLES, []), ([], 0))
        self.assertEqual(list(sample_times(11, 11, 1000)), [])

    def test_prefill_and_capped_catch_up(self):
        from PySide6.QtWidgets import QApplication
        from app.ui.wave_page import WavePage

        app = QApplication.instance() or QApplication([])
        self.addCleanup(app.processEvents)
        page = WavePage("HSS")
        self.addCleanup(page.close)
        page.populate([name for name, _ in EXAMPLES[:12]])
        page.rate.setCurrentIndex(page.rate.findData(50))
        ring = page.chart.samples
        sizes = []

        def record(block):
            sizes.append(len(block))
            ring.append(block)

        with patch("app.ui.wave_page.perf_counter", return_value=2.) as clock, \
                patch.object(page.chart, "append", new=record):
            page.start_preview()
            page.timer.stop()
            self.assertEqual(ring.size, 200_000)
            self.assertEqual(page.measured, 0)
            self.assertEqual(page.data_rate.text(), "—")
            np.testing.assert_array_equal(ring.view()[:, 0], np.arange(200_000)/20_000)
            clock.return_value = 17.
            page.generate()
        self.assertLessEqual(max(sizes), BLOCK_ROWS)
        self.assertEqual(sum(sizes), 200_000 + ring.limit)
        self.assertEqual(page.total, 300_000)
        times = 10. + np.arange(300_000-ring.limit, 300_000)/20_000
        np.testing.assert_array_equal(ring.view()[:, 0], times)
        np.testing.assert_array_equal(ring.view()[::101], reference(times[::101], range(12), True))
        self.assertEqual(page.sample_rate.text(), f"{ring.limit/15/1000:.2f} kHz")
        self.assertEqual(page.data_rate.text(), f"{ring.limit/15*page.sample_bytes/1000:.1f} KB/s")
