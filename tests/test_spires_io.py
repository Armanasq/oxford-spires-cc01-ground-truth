import sys
import tempfile
import unittest
import zipfile
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # also importable under python -I / pytest
from spires_io import interp, pcd_layout, read_pcd_xyz, scans, tf, tum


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

    def test_quaternion_is_scalar_last(self):
        # hand calculation: q = (0, 0, sin 45, cos 45) is +90 deg about z, so x -> y
        ts, poses = self.load(f"0 0 0 0 0 0 {np.sin(np.pi / 4)} {np.cos(np.pi / 4)}\n")
        np.testing.assert_allclose(poses[0, :3, :3], [[0, -1, 0], [1, 0, 0], [0, 0, 1]], atol=1e-12)
        with self.assertRaises(ValueError):  # non-unit quaternion (e.g. a shifted column) is refused
            self.load("0 0 0 0 0 0 0.5 0.5\n")

    def test_interpolation_is_asymmetric_and_bounded(self):
        ts = np.array([0., .04])
        poses = np.repeat(np.eye(4)[None], 2, axis=0)
        poses[1, :3, :3] = Rotation.from_euler("z", 80, degrees=True).as_matrix(); poses[1, :3, 3] = [4., 0., 0.]
        out = interp(ts, poses, np.array([.01, .04 + 1e-9]))
        np.testing.assert_allclose(out[0, :3, 3], [1., 0., 0.])  # w = 0.25 from the first pose
        np.testing.assert_allclose(out[0, :3, :3], Rotation.from_euler("z", 20, degrees=True).as_matrix(), atol=1e-12)
        self.assertTrue(np.isnan(out[1]).all())  # no extrapolation past the last pose

    def test_gap_limit_is_60ms(self):
        ts = np.array([0., .07, .12]); poses = np.repeat(np.eye(4)[None], 3, axis=0)
        out = interp(ts, poses, np.array([.03, .10]))
        self.assertTrue(np.isnan(out[0]).all())  # 70 ms interval > 60 ms
        self.assertTrue(np.isfinite(out[1]).all())  # 50 ms interval

    def test_slightly_non_unit_quaternion_rejected(self):
        with self.assertRaises(ValueError):
            self.load("0 0 0 0 0 0 0 1.001\n")

    def test_exact_sample_after_gap(self):
        ts = np.array([0., 1., 1.02]); poses = np.repeat(np.eye(4)[None], 3, axis=0); poses[1, 0, 3] = 7.
        out = interp(ts, poses, np.array([.5, 1.]))
        self.assertTrue(np.isnan(out[0]).all())  # inside the 1 s gap
        np.testing.assert_array_equal(out[1], poses[1])  # the stored pose itself


class GeometryAndPcdTests(unittest.TestCase):
    def test_tf_applies_rotation_then_translation(self):
        T = np.eye(4); T[:3, :3] = Rotation.from_euler("z", 90, degrees=True).as_matrix(); T[:3, 3] = [10, 0, 0]
        np.testing.assert_allclose(tf(np.array([[1., 0, 0]], np.float32), T), [[10, 1, 0]], atol=1e-6)

    def pcd(self, fields, size, typ, count, n, rec_bytes, extra=b""):
        head = (f"VERSION 0.7\nFIELDS {fields}\nSIZE {size}\nTYPE {typ}\nCOUNT {count}\nWIDTH {n}\nHEIGHT 1\n"
                f"VIEWPOINT 0 0 0 1 0 0 0\nPOINTS {n}\nDATA binary\n").encode()
        return head + rec_bytes + extra

    def test_pcd_layout_with_count_and_padding(self):
        # the map's layout: intensity, rgb, x y z, 4 pad bytes (24 B); a reader that ignored COUNT would misread x
        dt = np.dtype([("i", "f4"), ("rgb", "f4"), ("x", "f4"), ("y", "f4"), ("z", "f4"), ("p", "u1", (4,))])
        rec = np.zeros(2, dt); rec["x"] = [1, 4]; rec["y"] = [2, 5]; rec["z"] = [3, 6]
        buf = self.pcd("intensity rgb x y z _", "4 4 4 4 4 1", "F F F F F U", "1 1 1 1 1 4", 2, rec.tobytes())
        np.testing.assert_array_equal(read_pcd_xyz(buf), [[1, 2, 3], [4, 5, 6]])
        layout, off, n = pcd_layout(buf, len(buf))
        self.assertEqual((layout.itemsize, n, off + n * 24), (24, 2, len(buf)))
        for bad in (buf + b"\0", buf[:-1]):  # byte accounting: one byte too many or too few is refused
            with self.assertRaises(ValueError):
                read_pcd_xyz(bad)

    def test_scans_in_time_order(self):
        # names whose digit count differs sort wrongly as text; scans() must sort by time
        dt = np.dtype([("x", "f4"), ("y", "f4"), ("z", "f4")]); rec = np.array([(5, 0, 0)], dt).tobytes()
        buf = self.pcd("x y z", "4 4 4", "F F F", "1 1 1", 1, rec)
        with tempfile.TemporaryDirectory() as d:
            zp = Path(d) / "c.zip"
            with zipfile.ZipFile(zp, "w") as z:
                for nm in ("cloud_10_5.pcd", "cloud_9_900000000.pcd", "cloud_10_40.pcd"):
                    z.writestr(nm, buf)
            out, n = scans(zp)
        self.assertEqual(n, 3)
        np.testing.assert_allclose([t for t, _ in out], [9.9, 10 + 5e-9, 10 + 40e-9])

    def test_scans_range_crop_nan_filter_and_duplicates(self):
        dt = np.dtype([("x", "f4"), ("y", "f4"), ("z", "f4")])
        rec = np.array([(0.5, 0, 0), (5, 0, 0), (np.nan, 0, 0), (40, 0, 0)], dt).tobytes()
        buf = self.pcd("x y z", "4 4 4", "F F F", "1 1 1", 4, rec)
        np.testing.assert_array_equal(read_pcd_xyz(buf), [[.5, 0, 0], [5, 0, 0], [40, 0, 0]])  # NaN row dropped
        with tempfile.TemporaryDirectory() as d:
            zp = Path(d) / "c.zip"
            with zipfile.ZipFile(zp, "w") as z: z.writestr("cloud_1_0.pcd", buf)
            (t, x), = scans(zp)[0]
            np.testing.assert_array_equal(x, [[5, 0, 0]])  # 1-30 m crop
            with zipfile.ZipFile(zp, "a") as z: z.writestr("a/cloud_1_0.pcd", buf)
            with self.assertRaises(ValueError):  # two clouds with one timestamp
                scans(zp)


class RigidFitTests(unittest.TestCase):
    def test_umeyama_recovers_known_transform(self):
        from traj_check import umeyama_se3
        X = np.random.default_rng(0).normal(size=(50, 3)); R = Rotation.from_euler("zyx", [59, 1, -2], degrees=True).as_matrix()
        t = np.array([-24.5, 19.9, 4.9]); Rf, tf_ = umeyama_se3(X, X @ R.T + t)
        np.testing.assert_allclose(Rf, R, atol=1e-10); np.testing.assert_allclose(tf_, t, atol=1e-10)
        with self.assertRaises(ValueError):
            umeyama_se3(X[:2], X[:2])

    def test_umeyama_never_returns_a_reflection(self):
        from traj_check import umeyama_se3
        X = np.random.default_rng(1).normal(size=(50, 3)); Rf, _ = umeyama_se3(X, X * [1, 1, -1])  # mirrored target
        self.assertAlmostEqual(np.linalg.det(Rf), 1.0)


if __name__ == "__main__":
    unittest.main()
