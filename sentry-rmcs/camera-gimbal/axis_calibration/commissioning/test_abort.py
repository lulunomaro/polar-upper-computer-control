"""No ROS imports or motors: exercise complete abort/restore/report paths."""
import importlib.util
import json
import math
from pathlib import Path
import sys
import tempfile
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import patch, MagicMock

fake = ModuleType("axis_step")
fake.rclpy = SimpleNamespace(init=lambda: None, shutdown=lambda: None)
with patch.dict(sys.modules, {"axis_step": fake}):
    fake.Probe = lambda: None
    spec = importlib.util.spec_from_file_location("automatic_under_test", Path(__file__).with_name("automatic_axes.py"))
    program = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(program)

class FakeProbe:
    def __init__(self, offline=False):
        self.offline = offline
        self.values = dict(board_serial="D4-B14D-9BA6-62BD-82C8-8C87-0F94",
            motor_layout="camera_gimbal", motor_command_torque_limit=.02,
            angle_feedback_source="motor", velocity_feedback_source="motor",
            yaw_travel_limit_enabled=True, bench_init_at_current_position=True,
            yaw_lower_limit=-.5, yaw_upper_limit=.26, pitch_lower_limit=-.26, pitch_upper_limit=.26,
            yaw_angle_kp=2., pitch_angle_kp=2., yaw_velocity_kp=.12, pitch_velocity_kp=.14,
            max_gimbal_torque=.02, yaw_angle_max_out=.1, pitch_angle_max_out=.1, yaw_velocity_max_out=.02, pitch_velocity_max_out=.02,
            yaw_velocity_ki=0., pitch_velocity_ki=0., yaw_velocity_max_iout=0., pitch_velocity_max_iout=0.,
            enable_output=False, rc_reference_max_lead_rad=.02, rc_yaw_angle_max_out=.1, max_abs_feedback_vel=.5,
            max_torque_slew_nm_s=.08, yaw_max_torque_slew_nm_s=.08)
        self.applied, self.samples = [], []
        self.node = SimpleNamespace(destroy_node=lambda: None)
    def spin(self, _): pass
    def get(self, node, names): return [self.values[n] for n in names]
    def params(self, values):
        self.applied.append(values.copy())
        self.values.update(values)
    def signal(self, *args): pass
    def feedback(self):
        if self.offline: raise RuntimeError("CAN1 ID 2 feedback missing/stale")
        return SimpleNamespace(output_enabled=False, output_active=False)

class AbortTests(unittest.TestCase):
    def test_successful_motion_closes_and_restores_all_temporary_limits(self):
        clock = [1.0]
        probe = FakeProbe()
        probe.motors = {i: (1., SimpleNamespace(angle=0., velocity=0., raw_current=0)) for i in (1, 2)}
        probe.max_command = 0.
        probe.spin = lambda seconds: clock.__setitem__(0, clock[0] + max(seconds, .01))
        probe.feedback = lambda: SimpleNamespace(
            output_enabled=probe.values['enable_output'], output_active=probe.values['enable_output'],
            yaw=probe.motors[1][1].angle, pitch=probe.motors[2][1].angle)
        def signal(axis, angle, enabled):
            if enabled:
                probe.motors[1 if axis == 'yaw' else 2][1].angle = angle
        probe.signal = signal
        with tempfile.TemporaryDirectory() as root:
            directory = Path(root) / 'success'
            with patch.object(program, 'DATA_ROOT', Path(root)), \
                 patch.object(program, 'Probe', return_value=probe), \
                 patch.object(program.time, 'monotonic', side_effect=lambda: clock[0]), \
                 patch.object(program, 'check_camera', return_value=1), \
                 patch.object(program, 'wait_stationary', side_effect=lambda p, b, s: p.feedback()), \
                 patch.object(program.subprocess, 'Popen', return_value=MagicMock()), \
                 patch.object(sys, 'argv', ['automatic_axes.py', '--directory', str(directory),
                     '--axes', 'yaw', '--step-rad', str(math.pi/18), '--stay-at-destination']):
                program.main()
            result = json.loads((directory / 'probe_result.json').read_text())
            self.assertTrue(result['complete'], result)
            self.assertTrue(result['outputs_off_confirmed'])
            self.assertFalse(probe.values['enable_output'])
            self.assertEqual(probe.values['rc_reference_max_lead_rad'], .02)
            self.assertEqual(probe.values['rc_yaw_angle_max_out'], .1)
            self.assertEqual(probe.values['max_abs_feedback_vel'], .5)
            self.assertEqual(probe.values['yaw_angle_max_out'], .1)

    def test_stationary_encoder_with_isolated_rpm_ticks(self):
        ticks = [(0.001*(i % 2), .20944 if i == 12 else 0) for i in range(100)]
        program.check_stationary({1: ticks, 2: ticks})
    def test_actual_slow_motion_is_rejected_despite_zero_rpm(self):
        samples = [(i*.0001, 0) for i in range(100)]
        with self.assertRaisesRegex(RuntimeError, "not stationary"):
            program.check_stationary({1: samples, 2: samples})
    def test_sustained_speed_is_rejected_despite_stationary_encoder(self):
        with self.assertRaisesRegex(RuntimeError, "not stationary"):
            program.check_stationary({1: [(0, .10472)]*100, 2: [(0, 0)]*100})
    def test_encoder_diagnostic_allows_dark_but_rejects_stale_camera(self):
        with tempfile.TemporaryDirectory() as root, patch.object(program.time, "monotonic", return_value=10.05):
            path = Path(root)/"camera.json"
            value = {"arrival_monotonic_s": 10., "valid": False, "brightness": 60., "reference_id": 1}
            path.write_text(json.dumps(value))
            self.assertEqual(program.check_camera(path, require_quality=False), 1)
            with self.assertRaises(RuntimeError): program.check_camera(path)
            path.write_text(json.dumps({**value, "brightness": 0}))
            self.assertEqual(program.check_camera(path, require_quality=False), 1)
            with self.assertRaises(RuntimeError): program.check_camera(path, require_quality=True)
            for field, invalid in (("brightness", -1), ("arrival_monotonic_s", 9.)):
                path.write_text(json.dumps({**value, field: invalid}))
                with self.assertRaises(RuntimeError): program.check_camera(path, require_quality=False)

    def test_ten_degree_probe_keeps_slow_ramp_and_displacement_guard(self):
        result = self.exercise(stop=True, extra=["--step-rad", str(math.pi/18), "--hold-seconds", "4",
                                                "--settle-seconds", "2"])
        self.assertAlmostEqual(result["reference_step_rad"], math.pi/18)
        self.assertGreaterEqual(result["ramp_seconds"], math.pi/18/.25)
        self.assertLessEqual(result["motion_limit_rad"], math.radians(12)+1e-9)

    def exercise(self, offline=False, stop=False, extra=()):
        with tempfile.TemporaryDirectory() as root:
            root = Path(root)
            directory = root/"batch"/"baseline"
            if stop: (root/"automatic.stop").touch()
            probe = FakeProbe(offline)
            with patch.object(program, "DATA_ROOT", root), patch.object(program, "Probe", return_value=probe), \
                 patch.object(sys, "argv", ["automatic_axes.py", "--directory", str(directory), *extra]):
                program.main()
            result = json.loads((directory/"probe_result.json").read_text())
            public = json.loads((root/"automatic_state.json").read_text())
            self.assertFalse(result["complete"])
            self.assertTrue(result["outputs_off_confirmed"])
            self.assertFalse(any(v.get("enable_output") is True for v in probe.applied))
            self.assertEqual(public["error"], result["error"])
            self.assertEqual(probe.values["yaw_velocity_kp"], .12)
            self.assertEqual(probe.values["pitch_velocity_kp"], .14)
            return result
    def test_nested_round_obeys_common_web_stop(self):
        self.assertEqual(self.exercise(stop=True)["error"], "web stop requested")
    def test_offline_motor_still_reports_and_restores_gains(self):
        self.assertIn("ID 2", self.exercise(offline=True)["error"])

if __name__ == "__main__": unittest.main()
