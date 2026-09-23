"""Exercise real callbacks without ROS. This does not test DDS or executor timing.

Run with Python's unittest discovery (no pytest/ROS installation required).
Import stubs are scoped and restored so they cannot mask real ROS package imports.
"""
import importlib.util
import math
from pathlib import Path
import sys
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import patch


class Message:
    def __init__(self, **kw):
        self.data = []
        self.header = SimpleNamespace(stamp=None)
        self.__dict__.update(kw)


class Publisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


class Node:
    def __init__(self, *_):
        pass

    def create_subscription(self, *_):
        pass

    def create_publisher(self, *_):
        return Publisher()

    def create_timer(self, *_):
        pass

    def get_logger(self):
        return SimpleNamespace(info=lambda *_: None)

    def get_clock(self):
        return SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: None))


def load_bridge():
    modules = {name: ModuleType(name) for name in (
        "rclpy", "rclpy.node", "rclpy.qos", "sentry_msgs", "sentry_msgs.msg",
        "std_msgs", "std_msgs.msg")}
    modules["rclpy.node"].Node = Node
    modules["rclpy.qos"].QoSProfile = Message
    modules["rclpy.qos"].ReliabilityPolicy = SimpleNamespace(BEST_EFFORT=0)
    modules["rclpy.qos"].qos_profile_sensor_data = None
    for name in ("Attitude", "GimbalState", "RefereeStatus", "SentryCommand"):
        setattr(modules["sentry_msgs.msg"], name, Message)
    modules["std_msgs.msg"].Float64MultiArray = Message
    modules["std_msgs.msg"].Int32 = Message
    path = Path(__file__).resolve().parents[1] / "sentry_tuner" / "autoaim_bridge.py"
    spec = importlib.util.spec_from_file_location("bridge_under_test", path)
    module = importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules, modules):
        spec.loader.exec_module(module)
    return module


bridge = load_bridge()


class CallbackTests(unittest.TestCase):
    def setUp(self):
        args = SimpleNamespace(glitch_jump=1.2, glitch_hold_sec=.25, loss_hold_sec=.3,
                               reacq_jump=1.2, reacq_confirm_sec=0., reacq_max_hold_sec=1.,
                               yaw_sign=1., yaw_offset=0., pitch_sign=1., pitch_offset=0.,
                               yaw_limit=math.pi, pitch_limit=1.3, ff_window_sec=.12,
                               ff_filter_sec=.08, feedback_timeout_sec=.3, ff_timeout_sec=.3)
        self.node = bridge.Bridge(args)
        self.clock = patch.object(bridge.time, "monotonic", return_value=1.)
        self.time = self.clock.start()
        self.addCleanup(self.clock.stop)
        self.node.on_att(Message(yaw=0., pitch=0., roll=0., gyro=[0., 0., 0.]))
        self.node.on_state(Message(yaw=0., pitch=0.))

    def track(self, yaw=0.):
        self.node.on_cmd(Message(data=[math.cos(yaw), math.sin(yaw), 0., 1., 1.]))

    def test_nan_is_not_clamped_into_a_valid_target(self):
        y, p = self.node.clamp(math.nan, math.nan)
        self.assertTrue(math.isnan(y) and math.isnan(p))

    def test_stale_feedback_cannot_be_restamped_as_fresh_command(self):
        self.time.return_value = 1.31
        self.track()
        self.assertEqual(self.node.cmd_pub.messages, [])

    def test_invalid_attitude_is_not_forwarded_or_used(self):
        self.node.on_att(Message(yaw=math.inf, pitch=0., roll=0., gyro=[0., 0., 0.]))
        self.track()
        self.assertEqual(len(self.node.imu_pub.messages), 1)
        self.assertEqual(self.node.cmd_pub.messages, [])

    def test_glitch_cannot_bypass_filter_through_feedforward(self):
        self.node.on_ff(Message(data=[0., 0., 1.]))
        self.track()
        self.time.return_value = 1.01
        self.track(2.)
        self.node.publish_ff()
        self.assertEqual(self.node.last_cmd[-1], "hold_glitch")
        self.assertEqual(self.node.ff_pub.messages[-1].data, [0., 0.])
        self.assertEqual(len(self.node.ff_hist), 0)

    def test_stale_upstream_feedforward_expires(self):
        self.node.on_ff(Message(data=[0., 0., 1.]))
        self.track()
        self.time.return_value = 1.5
        self.node.publish_ff()
        self.assertEqual(self.node.ff_pub.messages[-1].data, [0., 0.])

    def test_bad_frame_clears_feedforward(self):
        self.node.on_ff(Message(data=[0., 0., 1.]))
        self.track()
        self.node.on_cmd(Message(data=[math.nan, 0., 0., 1., 1.]))
        self.node.publish_ff()
        self.assertEqual(self.node.ff_pub.messages[-1].data, [0., 0.])

    def test_valid_tracking_still_publishes(self):
        self.track(.1)
        cmd = self.node.cmd_pub.messages[-1]
        self.assertTrue(cmd.gimbal_valid and cmd.tracking)
        self.assertAlmostEqual(cmd.gimbal_yaw, .1)

    def test_diagnostics_distinguish_loss_hold_from_new_observation(self):
        self.track(.1)
        self.time.return_value = 1.01
        self.node.on_cmd(Message(data=[math.nan, math.nan, math.nan, 0., 0.]))
        self.assertTrue(self.node.cmd_pub.messages[-1].tracking)
        diag = self.node.diagnostic_pub.messages[-1].data
        self.assertEqual(diag[1], bridge.DIAGNOSTIC_STATE['hold_loss'])
        self.assertEqual(diag[4], 0.)

    def test_diagnostics_preserve_requested_angle_during_reacquisition(self):
        self.node.filt.reacq_confirm_sec = .25
        self.node.filt.reacq_near_confirm_sec = .08
        self.track(.1)
        self.assertEqual(self.node.cmd_pub.messages[-1].gimbal_yaw, 0.)
        diag = self.node.diagnostic_pub.messages[-1].data
        self.assertEqual(diag[1], bridge.DIAGNOSTIC_STATE['hold_reacq'])
        self.assertAlmostEqual(diag[2], .1)

    def test_stale_and_bad_diagnostics_do_not_publish_commands(self):
        self.time.return_value = 1.31
        self.track()
        self.assertEqual(self.node.diagnostic_pub.messages[-1].data[1],
                         bridge.DIAGNOSTIC_STATE['stale_feedback'])
        self.node.on_cmd(Message(data=[]))
        self.assertEqual(self.node.diagnostic_pub.messages[-1].data[1],
                         bridge.DIAGNOSTIC_STATE['bad_frame'])
        self.assertEqual(self.node.cmd_pub.messages, [])


def load_tests(loader, tests, pattern):
    # Also run the existing pure-function regression suite through the SAME module.
    path = Path(__file__).with_name("test_autoaim_bridge_math.py")
    spec = importlib.util.spec_from_file_location("bridge_math_under_test", path)
    module = importlib.util.module_from_spec(spec)
    package = ModuleType("sentry_tuner")
    with patch.dict(sys.modules, {"sentry_tuner": package,
                                 "sentry_tuner.autoaim_bridge": bridge}):
        spec.loader.exec_module(module)
    for name, fn in vars(module).items():
        if name.startswith("test_") and callable(fn):
            tests.addTest(unittest.FunctionTestCase(fn))
    return tests


if __name__ == "__main__":
    unittest.main()
