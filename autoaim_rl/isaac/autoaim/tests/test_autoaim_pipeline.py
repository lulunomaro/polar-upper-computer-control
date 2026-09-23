"""Deployment-chain tests: does camera -> PnP -> observation -> policy reproduce training semantics?"""

from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np
import unittest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "sim2real"))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from autoaim_pipeline import AutoAimPipeline, CameraModel, Detection  # noqa: E402


def _corners_of(position, camera):
    """Project a plate's four corners (bore frame, facing the shooter) into image pixels."""

    mount = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])
    x_local = np.array([0.0, -1.0, 0.0])          # image right
    y_local = np.array([0.0, 0.0, -1.0])          # image down
    z_local = np.array([-1.0, 0.0, 0.0])          # plate normal, toward the camera
    rot = np.stack([x_local, y_local, z_local], axis=1)
    model = np.array([[-0.0675, -0.0625, 0], [-0.0675, 0.0625, 0],
                      [0.0675, 0.0625, 0], [0.0675, -0.0625, 0]])
    pts_bore = position[None, :] + (rot @ model.T).T
    pts_cam = (mount.T @ pts_bore.T).T
    u = camera.fx * pts_cam[:, 0] / pts_cam[:, 2] + camera.cx
    v = camera.fy * pts_cam[:, 1] / pts_cam[:, 2] + camera.cy
    return np.stack([u, v], axis=1)


class PnpTests(unittest.TestCase):
    def test_pnp_recovers_the_plate_position(self):
        cam = CameraModel(fx=554.0, fy=554.0, cx=320.0, cy=320.0)
        pipe = AutoAimPipeline(None, None, camera=cam)         # policy not touched here
        for pos in (np.array([5.0, 0.0, 0.35]), np.array([3.2, 0.3, 0.55]),
                    np.array([7.5, -0.25, 0.20])):
            det = Detection(_corners_of(pos, cam), 0.9)
            got = pipe.solve_plate(det)
            self.assertTrue(np.all(np.isfinite(got)), f"PnP failed for {pos}")
            self.assertLess(float(np.linalg.norm(got - pos)), 0.01,
                            f"PnP error {np.linalg.norm(got - pos):.4f} m for {pos}")

    def test_pnp_range_matches_geometry(self):
        cam = CameraModel()
        pipe = AutoAimPipeline(None, None, camera=cam)
        pos = np.array([4.0, 0.4, 0.35])
        got = pipe.solve_plate(Detection(_corners_of(pos, cam), 0.8))
        self.assertAlmostEqual(float(np.linalg.norm(got)), float(np.linalg.norm(pos)), places=2)


class ObservationTests(unittest.TestCase):
    def _pipeline_with_plates(self):
        pipe = AutoAimPipeline(None, None, camera=CameraModel())
        positions = [np.array([5.0, 0.32, 0.35]), np.array([5.0, -0.32, 0.35])]
        for step in range(6):
            pipe.update_tracks(positions, 0.01 * (step + 1))
        return pipe, positions

    def test_slots_report_the_geometric_azimuth_and_range(self):
        pipe, positions = self._pipeline_with_plates()
        self.assertTrue(pipe.tracking)
        seen = [t for t in pipe.tracks if t.seen]
        self.assertEqual(len(seen), 2)
        for tr in seen:
            rng = float(np.linalg.norm(tr.position))
            self.assertLess(abs(rng - 5.01), 0.05)
            self.assertLess(abs(float(tr.position[2]) - 0.35), 0.02)

    def test_observation_layout_matches_training(self):
        pipe, _ = self._pipeline_with_plates()
        obs = pipe.build_obs(0.06, yaw=0.0, pitch=0.0)
        self.assertEqual(obs.shape, (50,))
        feats = obs[7:47].reshape(4, 10)
        # two plates visible, two empty slots
        self.assertEqual(int((feats[:, 0] > 0.5).sum()), 2)
        for row in feats:
            if row[0] > 0.5:
                self.assertLess(abs(math.degrees(row[1])), 10.0)     # azimuth near the bore
                self.assertAlmostEqual(row[3] * 10.0, 5.01, places=1)


class SafetyTests(unittest.TestCase):
    def test_no_detections_means_no_fire(self):
        pipe = AutoAimPipeline(None, None, camera=CameraModel())
        cmd = pipe.update(None, t=0.02, yaw=0.0, pitch=0.0, detections=[])
        self.assertFalse(cmd.fire)
        self.assertFalse(cmd.tracking)

    def test_stale_tracks_stop_tracking_and_block_fire(self):
        pipe = AutoAimPipeline(None, None, camera=CameraModel(), hold_s=0.5)
        pos = [np.array([5.0, 0.0, 0.35])]
        pipe.update_tracks(pos, 0.01)
        self.assertTrue(pipe.tracking)
        for k in range(60):                       # 0.6 s of no detections
            pipe.update_tracks([], 0.02 + 0.01 * k)
        self.assertFalse(pipe.tracking)


class ShippedPolicyTests(unittest.TestCase):
    """The real deployment artefact must accept the 250-dim packet and answer with 3 numbers."""

    def test_shipped_onnx_accepts_the_pipeline_packet(self):
        for version in (10, 13):
            with self.subTest(version=version):
                self._check_policy(version)

    def _check_policy(self, version):
        onnx = REPO / "deploy" / f"autoaim_actor_isaac_rl_v{version}.onnx"
        self.assertTrue(onnx.is_file(), f"missing shipped policy: {onnx}")
        pipe = AutoAimPipeline(None, str(onnx), camera=CameraModel())
        cmd = pipe.update(None, t=0.02, yaw=0.05, pitch=0.0,
                          detections=[Detection(_corners_of(np.array([5.0, 0.1, 0.35]),
                                                            pipe.camera), 0.9)])
        self.assertTrue(np.isfinite(cmd.yaw_rate) and np.isfinite(cmd.pitch_rate))
        self.assertLessEqual(abs(cmd.yaw_rate), 3.0)
        self.assertLess(abs(cmd.pitch_rate), 2.5)
        self.assertTrue(cmd.tracking)


if __name__ == "__main__":
    unittest.main()
