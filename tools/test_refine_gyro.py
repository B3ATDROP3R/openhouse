"""Run with python3 tools/test_refine_gyro.py (requires NumPy)."""
import contextlib
import io
from pathlib import Path
import tempfile
import unittest

import numpy as np

from refine_gyro import Capture


class ReplayTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.raw = Path(tmp.name) / "imu.csv"
        self.reference = Path(tmp.name) / "poses.csv"
        self.reference.write_text("serial,reference_s,elapsed_s,segment,lh_w,lh_x,lh_y,lh_z\n" +
                                  "".join(f"A,{i/50},{i/50-4},1,1,0,0,0\n" for i in range(200, 1500)))

    def capture(self, mask):
        self.raw.write_text("serial,device_s,ax,ay,az,gx,gy,gz,saturated\n" +
                            "".join(f"A,{i/100},0,9.81,0,0,{int(750 <= i < 1250)},0,{mask if i == 800 else 0}\n"
                                    for i in range(3101)))
        return Capture(self.raw, self.reference, "A", self.replay)

    @staticmethod
    def replay(x, count, matrix, output):
        output[:] = [1., 0., 0., 0.]
        return 0

    def test_invalid_gyro_or_mask(self):
        for mask in (8, 32, -1, 1.5):
            with self.subTest(mask=mask), self.assertRaisesRegex(ValueError, "clipped gyro"):
                self.capture(mask)

    def test_accel_mask_retained_and_report(self):
        c = self.capture(4)
        self.assertEqual(c.x[800, 7], 4)
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            c.report({"matrix": np.eye(3), "delay_ms": 3.0})
        self.assertEqual(out.getvalue().count("moving median 0.000"), 3)
        self.assertIn("matrix + delay", out.getvalue())


if __name__ == "__main__":
    unittest.main()
