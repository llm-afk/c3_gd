import math
import unittest

from PySide6.QtWidgets import QApplication

from app.communication.drive_status import CALIBRATE
from app.ui.task_window import TaskWindow
from app.ui.window import Window


class CalibrationTraceLayoutTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def test_three_tables_and_equivalent_error_mapping(self):
        w = Window(auto=False)
        w.timer.stop()
        tw = TaskWindow(w, CALIBRATE)
        try:
            tw.waiting = False
            # Q6 mechanical-count values. Keep distinct shapes so index ranges
            # cannot accidentally map to the same series.
            forward_values = []
            reverse_values = []
            fused_values = []
            for i in range(128):
                angle = i * 360 / 128
                forward = math.sin(math.radians(angle * 2))
                reverse = 0.5 * math.sin(math.radians(angle * 2 + 40))
                fused = (forward + reverse) / 2
                scale = 65536 * 64 / 360
                forward_values.append(round(forward * scale))
                reverse_values.append(round(reverse * scale))
                fused_values.append(round(fused * scale))
            values = forward_values + reverse_values + fused_values
            values += [round(math.sin(math.radians(i * 360 / 256 * 3)) * 65536 * 64 / 360)
                       for i in range(256)]
            self.assertEqual(len(values), 640)
            for start in range(0, 640, 16):
                tw.consume(CALIBRATE, dict(
                    stage=5, op=1, error=0, results=(0, 0, 0, 0), start=start,
                    points=tuple(values[start:start + 16]), dq=None,
                    finished=start + 16 == 640, epoch=1))
            tw.finish("已完成", True)
            samples = tw.summary()["samples"]
            self.assertEqual(samples, [128, 128, 128, 256])
            self.assertEqual(tw.plot.names, ("正扫误差表", "反扫误差表", "融合误差表"))
            self.assertEqual(tw.table.names, ("等效误差",))
            self.assertIn("正扫  128/128", tw.count.text())
            self.assertIn("反扫  128/128", tw.count.text())
            self.assertIn("融合  128/128", tw.count.text())
            self.assertIn("等效  256/256", tw.count.text())
            self.assertAlmostEqual(tw.plot.series[0][0], 0.0, places=3)
            self.assertAlmostEqual(tw.plot.series[1][0], 0.5 * math.sin(math.radians(40)), places=3)
            self.assertAlmostEqual(tw.table.series[0][0], 0.0, places=3)
        finally:
            tw.close()
            w.worker = None
            w.close()


if __name__ == "__main__":
    unittest.main()
