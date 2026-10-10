"""Timestamp rejection tests with no model, ROS, transport, or hardware access."""
import importlib.util
from pathlib import Path
import sys
import types
import unittest
from unittest.mock import Mock, patch


ROOT = Path(__file__).resolve().parents[1]


def load_loop():
    name = 'isolated_autoaim_loop'
    frame_stub = types.ModuleType('deployment.njust_frame')
    frame_stub.NjustFrame = object
    frame_stub.selected_sample = lambda frame: object()
    spec = importlib.util.spec_from_file_location(name, ROOT / 'deployment/autoaim_loop.py')
    loaded = importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules, {name: loaded, 'deployment.njust_frame': frame_stub}):
        spec.loader.exec_module(loaded)
    return loaded.AutoAimLoop


class LoopFailClosedTests(unittest.TestCase):
    def setUp(self):
        self.loop_type = load_loop()
        self.bridge = types.SimpleNamespace(step=Mock(side_effect=AssertionError('inference must be inhibited')))
        self.loop = self.loop_type(self.bridge)

    def feed(self, frame_time=1.0, gimbal_time=1.0):
        self.loop.on_gimbal(gimbal_time, 0.0, 0.0)
        self.loop.on_frame(types.SimpleNamespace(capture_t=frame_time))

    def assert_inhibited(self, now):
        command = self.loop.tick(now)
        self.assertFalse(command.fire)
        self.assertFalse(command.tracking)
        self.bridge.step.assert_not_called()
        return command

    def test_invalid_timeout_settings_are_rejected(self):
        for name in ('frame_timeout_s', 'gimbal_timeout_s'):
            for value in (0, -1, float('nan'), float('inf'), -float('inf')):
                with self.subTest(name=name, value=value), self.assertRaises(ValueError):
                    self.loop_type(self.bridge, **{name: value})

    def test_stale_future_and_nonfinite_gimbal_state_inhibit_inference(self):
        for stamp in (0.0, 2.0, float('nan'), float('inf'), -float('inf')):
            with self.subTest(stamp=stamp):
                self.loop.reset()
                self.feed(gimbal_time=stamp)
                self.assertEqual(self.assert_inhibited(1.0).reason, 'stale_or_invalid_gimbal_state')
                self.assertIsNone(self.loop._pending)

    def test_stale_future_and_nonfinite_frame_inhibit_inference(self):
        for stamp in (0.0, 2.0, float('nan'), float('inf'), -float('inf')):
            with self.subTest(stamp=stamp):
                self.loop.reset()
                self.feed(frame_time=stamp)
                self.assertEqual(self.assert_inhibited(1.0).reason, 'stale_feed')
                self.assertIsNone(self.loop._pending)

    def test_rejected_future_frame_is_not_replayed_when_clock_catches_up(self):
        self.feed(frame_time=2.0)
        self.assert_inhibited(1.0)
        self.loop.on_gimbal(2.0, 0.0, 0.0)
        self.assert_inhibited(2.0)

    def test_missing_or_nonfinite_gimbal_cannot_defer_a_future_frame(self):
        for invalid_state in (None, float('nan')):
            with self.subTest(invalid_state=invalid_state):
                self.loop.reset()
                self.loop.on_frame(types.SimpleNamespace(capture_t=2.0))
                if invalid_state is not None:
                    self.loop.on_gimbal(1.0, invalid_state, 0.0)
                self.assert_inhibited(1.0)
                self.assertIsNone(self.loop._pending)
                self.loop.on_gimbal(2.0, 0.0, 0.0)
                self.assert_inhibited(2.0)

    def test_rejected_future_gimbal_requires_new_gimbal_input(self):
        self.feed(gimbal_time=2.0)
        self.assert_inhibited(1.0)
        self.assertIsNone(self.loop._gimbal_t)
        self.loop.on_frame(types.SimpleNamespace(capture_t=2.0))
        self.assertEqual(self.assert_inhibited(2.0).reason, 'no_gimbal_state')

    def test_shadow_telemetry_is_current_tick_only(self):
        raw = types.SimpleNamespace(yaw_ref=0.0, pitch_ref=0.0, fire=False,
            tracking=False, delta=(0.0, 0.0, 0.0), flight_time=0.0, reason='mock')
        self.bridge.step = Mock(return_value=raw)
        self.feed()
        command = self.loop.tick(1.0)
        self.assertIs(command.telemetry['shadow_command'], raw)
        self.assertIsNotNone(command.telemetry['shadow_sample'])
        held = self.loop.tick(1.01)
        self.assertFalse(held.fire)
        self.assertEqual(held.telemetry, {})
        self.bridge.step.assert_called_once()

    def test_nonfinite_clock_does_not_poison_last_tick(self):
        for now in (float('nan'), float('inf'), -float('inf')):
            with self.subTest(now=now):
                self.loop.reset()
                self.feed()
                self.assertEqual(self.assert_inhibited(now).reason, 'invalid_clock')
                self.assertIsNone(self.loop._last_tick)
                self.assertIsNone(self.loop._pending)

    def test_clock_regression_inhibits_inference(self):
        self.assert_inhibited(2.0)
        self.feed()
        self.assertEqual(self.assert_inhibited(1.0).reason, 'clock_regression')
        self.assertEqual(self.loop._last_tick, 2.0)


if __name__ == '__main__':
    unittest.main()
