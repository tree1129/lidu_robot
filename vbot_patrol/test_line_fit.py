"""Offline diagnostics only. A repeatable local fit cannot certify SLAM tracking."""

import unittest
from importlib.util import find_spec

HAS_ANALYSIS = all(find_spec(name) is not None for name in ("numpy", "PIL", "scipy"))
if HAS_ANALYSIS:
    import numpy as np

    import line_fit as fit


@unittest.skipUnless(HAS_ANALYSIS, "requires NumPy, Pillow and SciPy")
class LineFitTests(unittest.TestCase):
    def assert_candidates(self, peaks, seed, radius, turn):
        self.assertTrue(1 <= len(peaks) <= 4)
        previous = 1.0
        for score, pose in peaks:
            self.assertTrue(0 <= score <= previous)
            previous = score
            # solve bounds x and y independently, with yaw in degrees.
            limit = np.array([radius, radius, turn]) + 1e-9
            self.assertTrue(np.all(np.abs(pose - seed) <= limit), pose)

    def test_two_recordings_and_wrong_headings(self):
        grid = fit.grid_cloud()
        tree = fit.cKDTree(grid)
        seed = np.array([1.02, -0.127, 2.21])
        best = []
        last_stamp = -float("inf")
        for tag in ("A", "B"):
            points, meta = fit.cloud(tag)
            self.assertGreater(meta[0]["lidar_stamp"], last_stamp)
            last_stamp = meta[-1]["lidar_stamp"]
            peaks = fit.solve(points, grid, seed)
            self.assert_candidates(peaks, seed, 2.0, 15.0)
            score, pose = peaks[0]
            best.append(pose)
            # Dataset regression tolerances, not thresholds to enable navigation.
            self.assertGreater(score, 0.53)
            self.assertGreater(score - peaks[1][0], 0.15)
            self.assertLess(np.linalg.norm(pose[:2] - [0.935, -0.04]), 0.05)
            self.assertAlmostEqual(pose[2], 2.55, delta=0.35)
            median, _, hit20, _, quality = fit.metrics(tree, points, pose)
            self.assertLess(median, 0.11)
            self.assertGreater(hit20, 0.64)
            self.assertAlmostEqual(quality, score, places=4)
            for delta in (90.0, 180.0):
                with self.subTest(tag=tag, yaw_error=delta):
                    wrong = seed + [0.0, 0.0, delta]
                    alternatives = fit.solve(points, grid, wrong)
                    self.assert_candidates(alternatives, wrong, 2.0, 15.0)
                    self.assertLess(alternatives[0][0], score - 0.2)
        self.assertLess(np.linalg.norm(best[0][:2] - best[1][:2]), 0.04)
        self.assertLess(abs(best[0][2] - best[1][2]), 0.2)

    def test_known_se2_and_excluded_solution(self):
        rng = np.random.default_rng(9423)
        points = rng.uniform((-1.0, -1.5), (2.0, 1.0), (96, 2))
        truth = np.array([3.24, -1.76, -29.0])
        seed = np.array([3.0, -1.6, -24.0])
        # Generate independent ground truth to catch axis, sign and unit errors.
        x, y = points.T
        angle = np.deg2rad(truth[2])
        c, s = np.cos(angle), np.sin(angle)
        reference = np.column_stack((c * x - s * y, s * x + c * y)) + truth[:2]
        peaks = fit.solve(points, reference, seed, radius=0.4, turn=9.0)
        self.assert_candidates(peaks, seed, 0.4, 9.0)
        score, pose = peaks[0]
        self.assertGreater(score, 0.999)
        np.testing.assert_allclose(pose, truth, atol=0.005, rtol=0.0)
        limited = fit.solve(points, reference, seed, radius=0.1, turn=2.0, step=1.0)
        self.assert_candidates(limited, seed, 0.1, 2.0)
        self.assertLess(limited[0][0], score - 0.2)


if __name__ == "__main__":
    unittest.main()
