"""Local deployment regressions; requires NumPy/OpenCV/ORT, not Isaac or torch."""
import math
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "sim2real"))
from autoaim_pipeline import AutoAimPipeline, OBS_FIFO


class Session:
    def __init__(self, action=None, dtype="tensor(float)"):
        self.action = action
        self.dtype = dtype
        self.tensor = None

    def get_inputs(self):
        shape = [1, 3, 640, 640] if self.action is None else [None, 250]
        return [SimpleNamespace(name="input", type=self.dtype, shape=shape)]

    def run(self, _, feeds):
        self.tensor = feeds["input"]
        if self.action is not None:
            return [np.array([self.action], dtype=np.float32)]
        out = np.zeros((1, 1, 22), dtype=np.float32)
        out[..., 8] = -100
        return [out]


class PipelineRegressions(unittest.TestCase):
    def test_detector_uses_rgb_and_model_dtype(self):
        for dtype, expected in (("tensor(float)", np.float32),
                                ("tensor(float16)", np.float16)):
            with self.subTest(dtype=dtype):
                pipe = AutoAimPipeline(None, None)
                pipe.detector = Session(dtype=dtype)
                img = np.zeros((640, 640, 3), dtype=np.uint8)
                img[:] = [0, 127, 255]
                pipe.detect(img)
                self.assertEqual(pipe.detector.tensor.dtype, expected)
                np.testing.assert_allclose(pipe.detector.tensor[0, :, 0, 0],
                                           [1, 127/255, 0], atol=0.001)

    def test_motion_uses_elapsed_time_not_one_millisecond(self):
        pipe = AutoAimPipeline(None, None, tracker_gain=1.0)
        pipe.update_tracks([np.array([5., 0., 0.])], 1.0)
        pipe.update_tracks([np.array([5., .1, 0.])], 1.1)
        self.assertAlmostEqual(pipe.tracks[0].velocity[1], 1., places=6)
        pipe.update_tracks([], 1.2)
        self.assertAlmostEqual(pipe.tracks[0].position[1], .2, places=6)

    def test_zero_timestamp_ages_out(self):
        pipe = AutoAimPipeline(None, None, hold_s=.3)
        pipe.update_tracks([np.array([5., 0., 0.])], 0.0)
        pipe.update_tracks([], .4)
        self.assertFalse(pipe.tracking)

    def test_new_plate_does_not_overwrite_live_slot(self):
        pipe = AutoAimPipeline(None, None)
        a, b = np.array([5., 0., 0.]), np.array([5., 1., 0.])
        pipe.update_tracks([a], 0.0)
        pipe.update_tracks([b, a], .01)
        self.assertEqual(sum(t.seen for t in pipe.tracks), 2)
        np.testing.assert_allclose(pipe.tracks[0].position, a)

    def test_fifo_memory_is_bounded(self):
        pipe = AutoAimPipeline(None, None)
        for k in range(200):
            pipe.update(None, k * .01, 0., 0., detections=[])
        self.assertEqual(len(pipe.fifo), OBS_FIFO)

    def test_time_feature_is_normalized(self):
        pipe = AutoAimPipeline(None, None)
        pipe.t0 = 100.
        self.assertAlmostEqual(pipe.build_obs(103., 0., 0.)[5], .5)
        self.assertEqual(pipe.build_obs(120., 0., 0.)[5], 1.)

    def test_nonfinite_policy_output_does_not_turn_into_full_speed(self):
        pipe = AutoAimPipeline(None, None)
        pipe.policy = Session([np.inf, 0., 1.])
        pipe.update_tracks([np.array([5., 0., 0.])], 1.)
        cmd = pipe.update(None, 1.01, 0., 0., detections=[])
        self.assertEqual(cmd.yaw_rate, 0.)
        self.assertFalse(cmd.fire)

    def test_no_tracking_means_zero_motion(self):
        pipe = AutoAimPipeline(None, None)
        pipe.policy = Session([1., -1., 1.])
        cmd = pipe.update(None, 0., 0., 0., detections=[])
        self.assertEqual((cmd.yaw_rate, cmd.pitch_rate, cmd.fire), (0., 0., False))

    def test_elevation_rate_matches_finite_difference(self):
        pipe = AutoAimPipeline(None, None)
        p, v = np.array([5., .3, .4]), np.array([.2, .1, .5])
        pipe.update_tracks([p], 1.)
        pipe.tracks[0].velocity = v
        obs = pipe.build_obs(1., 0., 0.)
        elev = lambda x: math.atan2(x[2], math.hypot(x[0], x[1]))
        expected = (elev(p + v * 1e-5) - elev(p)) / 1e-5
        self.assertAlmostEqual(obs[13], expected, places=5)

    def test_capture_pose_removes_camera_rotation_from_target_motion(self):
        pipe = AutoAimPipeline(None, None, tracker_gain=1.)
        world = np.array([5., 1., .5])
        for t, yaw, pitch in ((1., .2, .1), (1.1, .3, .2)):
            cy, sy, cp, sp = math.cos(yaw), math.sin(yaw), math.cos(pitch), math.sin(pitch)
            rot = np.array([[cy*cp, -sy, -cy*sp], [sy*cp, cy, -sy*sp], [sp, 0., cp]])
            pipe.observe_positions([rot.T @ world], t, yaw, pitch)
        np.testing.assert_allclose(pipe.tracks[0].position, world, atol=1e-10)
        np.testing.assert_allclose(pipe.tracks[0].velocity, 0., atol=1e-10)
        obs = pipe.build_obs(1.1, .3, .2)
        self.assertAlmostEqual(obs[8], math.atan2(1., 5.) - .3)
        self.assertAlmostEqual(obs[9], math.atan2(.5, math.hypot(5., 1.)) - .2)

    def test_replayed_frame_cannot_keep_target_fresh(self):
        pipe = AutoAimPipeline(None, None, hold_s=.3)
        pipe.policy = Session([.5, 0., 1.])
        for k in range(50):
            pipe.observe_positions([np.array([5., 0., 0.])], 0., 0., 0.)
            cmd = pipe.command(k * .01, 0., 0.)
        self.assertFalse(cmd.tracking)
        self.assertEqual((cmd.yaw_rate, cmd.fire), (0., False))

    def test_control_tick_does_not_run_detector_and_clears_stale_motion(self):
        pipe = AutoAimPipeline(None, None)
        pipe.policy = Session([.5, 0., 1.])
        pipe.detect = lambda _: self.fail("control invoked detector")
        pipe.observe_positions([np.array([5., 0., 0.])], 0., 0., 0.)
        self.assertGreater(pipe.command(.01, 0., 0.).yaw_rate, 0.)
        cmd = pipe.command(.21, 0., 0.)
        self.assertTrue(cmd.tracking)  # retains a track for reacquisition
        self.assertFalse(cmd.debug["fresh"])
        self.assertEqual((cmd.yaw_rate, cmd.fire), (0., False))

    def test_invalid_feedback_never_reaches_onnx(self):
        for bad in (math.nan, math.inf, -math.inf):
            pipe = AutoAimPipeline(None, None)
            pipe.policy = Session([1., 1., 1.])
            cmd = pipe.command(0., bad, 0.)
            self.assertIsNone(pipe.policy.tensor)
            self.assertEqual((cmd.yaw_rate, cmd.pitch_rate, cmd.fire), (0., 0., False))

    def test_backwards_control_time_is_rejected(self):
        pipe = AutoAimPipeline(None, None)
        pipe.command(1., 0., 0.)
        cmd = pipe.command(.5, 0., 0.)
        self.assertEqual(cmd.debug["reason"], "invalid_feedback_or_time")
        self.assertEqual(pipe._last_t, 1.)

    def test_input_positions_are_not_aliased(self):
        pipe = AutoAimPipeline(None, None)
        position = np.array([5., 0., 0.])
        pipe.update_tracks([position], 0.)
        position[0] = 999.
        self.assertEqual(pipe.tracks[0].position[0], 5.)

    def test_bad_configuration_is_rejected(self):
        for key in ("bullet_speed", "yaw_rate_max", "pitch_rate_max", "hold_s",
                    "tracker_gain", "episode_seconds", "fresh_s"):
            with self.subTest(key=key), self.assertRaises(ValueError):
                AutoAimPipeline(None, None, **{key: math.nan})


if __name__ == "__main__":
    unittest.main()
