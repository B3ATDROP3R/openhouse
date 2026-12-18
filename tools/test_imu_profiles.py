import unittest
import numpy as np

from imu_profiles import G, Holds, correction, fit, set_accel


class Profiles(unittest.TestCase):
    def test_six_directions(self):
        bias = np.array([.1, -.07, .25])
        scale = np.array([1.01, .98, .995])
        poses = np.vstack([np.eye(3), -np.eye(3)]) * G / scale + bias
        result = fit(poses)
        np.testing.assert_allclose(result["acc_bias"], bias, atol=.001)
        np.testing.assert_allclose(result["acc_scale"], scale, atol=.001)

    def test_duplicate_and_unbalanced_holds(self):
        h = Holds()
        for i in range(500):
            h.add([i*.004, 0, G, 0, 0, 0, 0, 0])
        self.assertEqual(len(h.poses), 1)
        with self.assertRaises(ValueError):
            fit(h.poses * 6)

    def test_motion_and_clipping(self):
        h = Holds()
        for i in range(500):
            h.add([i*.004, 0, G, 0, 0, .4 if i < 250 else 0, 0, int(i >= 250)])
        self.assertFalse(h.poses)

    def test_preserves_gyro_and_other_devices(self):
        old = {"matrix": np.eye(3).tolist(), "delay_ms": 3}
        p = {"one": old, "two": old}
        set_accel(p, "one", correction([0]*3, [1]*3, "device"))
        self.assertEqual(p["one"]["delay_ms"], 3)
        self.assertNotIn("acc_bias", p["two"])
        with self.assertRaises(ValueError):
            correction([np.nan]*3, [1]*3, "device")


if __name__ == "__main__":
    unittest.main()
