import tempfile
import unittest
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from automine import Scene, timestamp_ns
from odometry import SECOND, read_poses, score
from project_front import project
from run_baseline import icp


class DevkitTests(unittest.TestCase):
    def test_camera_rotation_is_compared_in_body_axes(self):
        times = np.arange(4) * SECOND
        positions = np.zeros((4, 3))
        body = Rotation.from_euler("z", [0, 5, 10, 15], degrees=True)
        camera_from_body = Rotation.from_euler("x", 90, degrees=True)
        camera = camera_from_body * body * camera_from_body.inv()
        result = score((times, positions, body), (times, positions, camera),
                       SECOND, camera_from_body)
        self.assertLess(result["rotation_rpe_1s_rmse_deg"], 1e-9)

    def test_icp_recovers_current_to_previous_transform(self):
        source = np.random.default_rng(7).uniform(-8, 8, (250, 3))
        rotation = Rotation.from_euler("z", 1, degrees=True)
        translation = np.array([0.2, -0.1, 0.15])
        target = rotation.apply(source) + translation
        result = icp(source, target, np.eye(4))
        np.testing.assert_allclose(result[:3, :3], rotation.as_matrix(), atol=1e-9)
        np.testing.assert_allclose(result[:3, 3], translation, atol=1e-9)

    def test_camera_index_fallback(self):
        with tempfile.TemporaryDirectory() as directory:
            scene = Path(directory) / "scene_0"
            for camera in range(6):
                data = scene / f"mav0/cam{camera}/data"
                data.mkdir(parents=True)
                (data / "1782614848.000000001.png").touch()
            frames = list(Scene(directory, "scene_0").frames())
            self.assertEqual(len(frames), 1)
            self.assertEqual(frames[0].timestamp_ns, 1782614848000000001)

    def test_tum_preserves_epoch_nanoseconds(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "estimate.tum"
            path.write_text("# trajectory\n" + "".join(
                f"1782614848.{offset:09d} {offset} 0 0 0 0 0 1\n" for offset in (3, 1, 2)))
            times, positions, _ = read_poses(path)
            np.testing.assert_array_equal(times - times[0], [0, 1, 2])
            np.testing.assert_array_equal(positions[:, 0], [1, 2, 3])

    def test_nearest_lidar(self):
        with tempfile.TemporaryDirectory() as directory:
            lidar = Path(directory) / "scene_0/LiDAR"
            lidar.mkdir(parents=True)
            for stamp in ("1782614848.000000003", "1782614848.000000001"):
                np.save(lidar / f"{stamp}.npy", [[1, 2, 3, 4]])
            scene = Scene(directory, "scene_0")
            query = timestamp_ns("1782614848.000000002")
            self.assertIsNone(scene.nearest_lidar(query, 0))
            scan = scene.nearest_lidar(query, 1)
            self.assertEqual(scan.timestamp_ns, query - 1)
            np.testing.assert_array_equal(scan.load_xyz(), [[1, 2, 3]])

    def test_projection_applies_translation_and_rejects_invalid_points(self):
        calibration = {
            "camera_model": "pinhole", "distortion_model": "radtan",
            "distortion_coeffs": [0, 0, 0, 0], "intrinsics": [10, 10, 20, 30],
            "resolution": [40, 60],
        }
        points = np.array([[0, 0, 2], [0, 0, -2], [100, 0, 2], [np.nan, 0, 2]])
        np.testing.assert_allclose(project(points, np.eye(3), [1, 0, 0], calibration),
                                   [[25, 30, 2]])

    def test_odometry_rigid_scale_and_gap(self):
        times = np.arange(41) * SECOND // 10
        seconds = times / SECOND
        positions = np.column_stack((seconds, seconds**2, np.zeros_like(seconds)))
        orientations = Rotation.identity(len(times))
        reference = times, positions, orientations
        transform = Rotation.from_euler("z", 35, degrees=True)
        estimate = times, transform.apply(positions) + [1, 2, 3], transform * orientations
        result = score(reference, estimate, SECOND // 4)
        self.assertLess(result["ape_rmse_m"], 1e-9)
        self.assertLess(result["rpe_1s_rmse_m"], 1e-9)
        scaled = score(reference, (times, 2 * positions, orientations), SECOND // 4)
        self.assertGreater(scaled["ape_rmse_m"], 1)
        self.assertGreater(scaled["rpe_1s_rmse_m"], 1)
        keep = (seconds <= 1.1) | (seconds >= 1.9)
        interrupted = score(reference, (times[keep], positions[keep], orientations[keep]), SECOND // 4)
        self.assertEqual(interrupted["grid_coverage"], 1)
        self.assertEqual(interrupted["rpe_pairs"], 3)


if __name__ == "__main__":
    unittest.main()
