import unittest

import numpy as np

from auto_imu import improves


class Selection(unittest.TestCase):
    def test_accepts_median_or_yaw_gain(self):
        before = np.array([2., 5., 1.])
        self.assertTrue(improves(before, np.array([1.8, 5., 1.])))
        self.assertTrue(improves(before, np.array([2., 5., .5])))

    def test_rejects_regressions_and_invalid_results(self):
        before = np.array([2., 5., 1.])
        for new in ([1., 6., 1.], [2., 3., 1.5], [2.1, 4., .2], [1., np.nan, .2], [1.99, 5., 1.]):
            with self.subTest(new=new):
                self.assertFalse(improves(before, np.array(new)))


if __name__ == "__main__":
    unittest.main()
