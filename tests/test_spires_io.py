import tempfile
import unittest
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from spires_io import interp, tum


class TrajectoryIOTests(unittest.TestCase):
    def load(self, content):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "trajectory.txt"
            path.write_text(content, encoding="utf-8")
            return tum(path)

    def test_single_pose_and_exact_timestamp(self):
        ts, poses = self.load("2 1 2 3 0 0 0 1\n")
        self.assertEqual(poses.shape, (1, 4, 4))
        np.testing.assert_array_equal(poses[0, :3, 3], [1, 2, 3])
        out = interp(ts, poses, np.array([1., 2., 3.]))
        self.assertTrue(np.isnan(out[0]).all())
        np.testing.assert_array_equal(out[1], poses[0])
        self.assertTrue(np.isnan(out[2]).all())

    def test_reject_bad_pose_rows(self):
        for bad in (
            "1 0 0 0 0 0 1\n",
            "1 nan 0 0 0 0 0 1\n",
            "1 0 0 0 0 0 0 0\n",
            "1 0 0 0 0 0 0 1\n1 1 0 0 0 0 0 1\n",
        ):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                self.load(bad)

    def test_interpolation_and_gap_exclusion(self):
        ts = np.array([0., .04, .20])
        poses = np.repeat(np.eye(4)[None], 3, axis=0)
        poses[1, :3, 3] = [2., 0., 0.]
        poses[1, :3, :3] = Rotation.from_euler("z", 90, degrees=True).as_matrix()
        out = interp(ts, poses, np.array([-.01, .02, .10, .21]))
        np.testing.assert_allclose(out[1, :3, 3], [1., 0., 0.])
        np.testing.assert_allclose(out[1, :3, :3], Rotation.from_euler("z", 45, degrees=True).as_matrix())
        self.assertTrue(np.isnan(out[[0, 2, 3]]).all())

    def test_invalid_time_axis(self):
        poses = np.repeat(np.eye(4)[None], 2, axis=0)
        with self.assertRaises(ValueError):
            interp([0., 0.], poses, [.01])


if __name__ == "__main__":
    unittest.main()
