"""Exercise production on_att and both production C++ on_imu bodies without ROS.

Run: EIGEN3_INCLUDE_DIR=/usr/include/eigen3 python3 -m unittest discover \
    -s ros2_ws/src/sentry_tuner/test -p test_autoaim_imu_contract.py -v
SENTRY_CONTRACT_ROOT may point at an older sentry-rmcs tree to reproduce failures.
Only ROS imports, message transport and logging are stubbed. Eigen and the RMCS
snapshot/clock headers are real. This does not test DDS, executor timing or hardware.
"""
from collections import deque
import importlib.util
import math
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import patch

ROOT = Path(os.environ.get("SENTRY_CONTRACT_ROOT", Path(__file__).resolve().parents[4]))
BRIDGE_PATH = ROOT / "ros2_ws/src/sentry_tuner/sentry_tuner/autoaim_bridge.py"


class Message:
    def __init__(self, **kw):
        self.data = []
        self.__dict__.update(kw)


class Publisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


def load_bridge():
    names = ("rclpy", "rclpy.node", "rclpy.qos", "rclpy.parameter",
             "rcl_interfaces", "rcl_interfaces.msg", "sentry_msgs", "sentry_msgs.msg",
             "std_msgs", "std_msgs.msg", "sentry_tuner", "sentry_tuner.ballistic_adjust")
    modules = {name: ModuleType(name) for name in names}
    modules["rclpy.node"].Node = object
    modules["rclpy.qos"].QoSProfile = Message
    modules["rclpy.qos"].ReliabilityPolicy = SimpleNamespace(BEST_EFFORT=0)
    modules["rclpy.qos"].qos_profile_sensor_data = None
    modules["rclpy.parameter"].Parameter = Message
    modules["rcl_interfaces.msg"].SetParametersResult = Message
    for name in ("Attitude", "GimbalState", "RefereeStatus", "SentryCommand"):
        setattr(modules["sentry_msgs.msg"], name, Message)
    modules["std_msgs.msg"].Float64MultiArray = Message
    modules["std_msgs.msg"].Int32 = Message
    spec = importlib.util.spec_from_file_location("imu_contract_bridge", BRIDGE_PATH)
    module = importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules, modules):
        spec.loader.exec_module(module)
    return module


bridge = load_bridge()


def make_node():
    # Run the real callback and clear_ff; no ROS node or unrelated parameters/files.
    node = bridge.Bridge.__new__(bridge.Bridge)
    node.att = node.att_t = None
    node.imu_pub = Publisher()
    node.ff_active = True
    node.ff_dir = (1., 2., 3.)
    node.ff_hist = deque([(1., 2., 3.)])
    node.ff_lp_yaw = node.ff_lp_pitch = node.ff_lp_t = 1.
    return node


def attitude(gyro=(0., 0., 0.), angles=(0., 0., 0.), stamp=123456):
    return Message(yaw=angles[0], pitch=angles[1], roll=angles[2],
                   gyro=list(gyro), gyro_timestamp_quarter_us=stamp)


def publish(gyro, angles=(0., 0., 0.)):
    node = make_node()
    node.on_att(attitude(gyro, angles))
    return node.imu_pub.messages[-1].data


def rotate_zyx(vector, angles):
    # Independent expected-value oracle: apply Rx, then Ry, then Rz directly.
    x, y, z = vector
    yaw, pitch, roll = angles
    y, z = math.cos(roll) * y - math.sin(roll) * z, math.sin(roll) * y + math.cos(roll) * z
    x, z = math.cos(pitch) * x + math.sin(pitch) * z, -math.sin(pitch) * x + math.cos(pitch) * z
    x, y = math.cos(yaw) * x - math.sin(yaw) * y, math.sin(yaw) * x + math.cos(yaw) * y
    return (x, y, z)


class CallbackContractTests(unittest.TestCase):
    def test_xyz_axis_order_and_signs(self):
        for gyro in ((0., 0., 0.), (1.25, 0., 0.), (-1.25, 0., 0.),
                     (0., 2.5, 0.), (0., -2.5, 0.), (0., 0., 3.75),
                     (0., 0., -3.75), (1.25, -2.5, 3.75)):
            with self.subTest(gyro=gyro):
                self.assertEqual(publish(gyro)[4:7], list(gyro))

    def test_nonfinite_angles_or_gyro_clear_existing_state(self):
        for slot in range(6):
            for bad in (math.nan, math.inf, -math.inf):
                with self.subTest(slot=slot, bad=bad):
                    node = make_node()
                    node.att, node.att_t = attitude(), 99.
                    values = [0.] * 6
                    values[slot] = bad
                    node.on_att(attitude(values[3:], values[:3]))
                    self.assertEqual(node.imu_pub.messages, [])
                    self.assertIsNone(node.att)
                    self.assertIsNone(node.att_t)
                    self.assertFalse(node.ff_active)
                    self.assertIsNone(node.ff_dir)
                    self.assertEqual(list(node.ff_hist), [])
                    self.assertEqual((node.ff_lp_yaw, node.ff_lp_pitch, node.ff_lp_t), (0., 0., 0.))

    def test_short_or_long_gyro_is_rejected_without_partial_state(self):
        for gyro in ([], [1.], [1., 2.], [1., 2., 3., 4.]):
            with self.subTest(gyro=gyro):
                node = make_node()
                node.att, node.att_t = attitude(), 99.
                node.on_att(attitude(gyro))
                self.assertEqual(node.imu_pub.messages, [])
                self.assertIsNone(node.att)
                self.assertIsNone(node.att_t)
                self.assertFalse(node.ff_active)
                self.assertEqual(list(node.ff_hist), [])

    def test_optional_stamp_and_callback_receipt_time_stay_unchanged(self):
        for stamp in (0, 123456, 2**32 - 1, None):
            with self.subTest(stamp=stamp):
                node = make_node()
                msg = attitude((1., -2., 3.), stamp=stamp)
                if stamp is None:
                    del msg.gyro_timestamp_quarter_us
                with patch.object(bridge.time, "monotonic", return_value=19.25):
                    node.on_att(msg)
                self.assertIs(node.att, msg)
                self.assertEqual(node.att_t, 19.25)
                self.assertEqual(len(node.imu_pub.messages[-1].data), 8)
                self.assertEqual(node.imu_pub.messages[-1].data[7], float(stamp or 0))


def extract_cpp_function(path, marker):
    text = path.read_text()
    start = text.index(marker)
    opening = text.index("{", start)
    depth = 1
    for pos in range(opening + 1, len(text)):
        depth += (text[pos] == "{") - (text[pos] == "}")
        if depth == 0:
            return text[start:pos + 1]
    raise AssertionError(f"Unclosed production function: {path}")


CPP_PREFIX = r'''
#include <rmcs_msgs/imu_snapshot.hpp>
#include <Eigen/Geometry>
#include <chrono>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>
#define RCLCPP_INFO_THROTTLE(...) do {} while (false)
namespace std_msgs::msg { struct Float64MultiArray { std::vector<double> data; }; }
struct SnapshotSink {
    std::vector<rmcs_msgs::ImuSnapshot> snapshots;
    void emit(const rmcs_msgs::ImuSnapshot& value) { snapshots.push_back(value); }
};
struct AdapterProbe {
    SnapshotSink imu_snapshot_;
'''
CPP_MAIN = r'''
};
int main() {
    std_msgs::msg::Float64MultiArray msg;
    std::size_t size;
    if (!(std::cin >> size)) return 2;
    for (std::size_t i = 0; i < size; ++i) {
        std::string token;
        if (!(std::cin >> token)) return 3;
        msg.data.push_back(std::stod(token));
    }
    AdapterProbe adapter;
    const auto before = std::chrono::steady_clock::now().time_since_epoch();
    adapter.on_imu(msg);
    const auto after = std::chrono::steady_clock::now().time_since_epoch();
    std::cout << std::setprecision(17) << adapter.imu_snapshot_.snapshots.size();
    if (!adapter.imu_snapshot_.snapshots.empty()) {
        const auto& snap = adapter.imu_snapshot_.snapshots.back();
        const auto gimbal_q = snap.orientation;
        const auto gimbal_gyro = snap.gyro_body;
        const auto world = gimbal_q * gimbal_gyro;
        const double velocity = @PRODUCTION_VELOCITY@;
        const auto stamp = snap.timestamp.time_since_epoch();
        using Duration = rmcs_msgs::BoardClock::duration;
        const bool host_receipt_time =
            stamp >= std::chrono::duration_cast<Duration>(before) &&
            stamp <= std::chrono::duration_cast<Duration>(after);
        std::cout << ' ' << snap.orientation.x() << ' ' << snap.orientation.y()
                  << ' ' << snap.orientation.z() << ' ' << snap.orientation.w()
                  << ' ' << snap.gyro_body.x() << ' ' << snap.gyro_body.y() << ' ' << snap.gyro_body.z()
                  << ' ' << world.x() << ' ' << world.y() << ' ' << world.z()
                  << ' ' << velocity << ' ' << host_receipt_time;
    }
    std::cout << '\n';
}
'''


class CrossLanguageContractTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cxx = shutil.which(os.environ.get("CXX", "g++"))
        eigen = Path(os.environ.get("EIGEN3_INCLUDE_DIR", "/usr/include/eigen3"))
        if not cxx or not (eigen / "Eigen/Geometry").is_file():
            raise unittest.SkipTest("C++ contract tests require a compiler and Eigen3; set EIGEN3_INCLUDE_DIR")
        cls.temp = tempfile.TemporaryDirectory(prefix="autoaim-imu-contract-")
        cls.addClassCleanup(cls.temp.cleanup)
        build = Path(cls.temp.name)
        component = (ROOT / "autaim/overrides/src/component.cpp").read_text()
        match = re.search(r"const auto velocity = (\(gimbal_q \* gimbal_gyro\)\.z\(\));", component)
        if not match:
            raise AssertionError("Production component yaw-velocity expression changed; review harness")
        cls.executables = {}
        for name, path in (("configured", "autaim/sentry_adapter/src/sentry_adapter.cpp"),
                           ("legacy", "rmcs_ws/src/sentry_adapter/src/sentry_adapter.cpp")):
            # Copy the complete function from the file under test, without rewriting it.
            method = extract_cpp_function(ROOT / path, "void on_imu(")
            source = build / (name + ".cpp")
            source.write_text(CPP_PREFIX + method + CPP_MAIN.replace("@PRODUCTION_VELOCITY@", match[1]))
            exe = build / name
            command = [cxx, "-std=c++17", "-O1", "-Wall", "-Wextra", "-Werror",
                       "-I" + str(eigen), "-I" + str(eigen.parent),
                       "-I" + str(ROOT / "rmcs_ws/src/rmcs_msgs/include"), str(source), "-o", str(exe)]
            subprocess.run(command, check=True, text=True, capture_output=True)
            cls.executables[name] = exe

    def consume(self, executable, data):
        result = subprocess.run([str(executable)], input=f"{len(data)} " + " ".join(map(repr, data)),
                                text=True, capture_output=True, check=True)
        return list(map(float, result.stdout.split()))

    def assert_vector(self, actual, expected):
        self.assertEqual(len(actual), len(expected))
        for value, target in zip(actual, expected):
            self.assertAlmostEqual(value, target, places=12)

    def test_pure_yaw_pitch_roll_and_signs_across_both_adapters(self):
        for name, exe in self.executables.items():
            for gyro in ((0., 0., 2.), (0., 0., -2.), (0., 3., 0.),
                         (0., -3., 0.), (4., 0., 0.), (-4., 0., 0.)):
                with self.subTest(adapter=name, gyro=gyro):
                    got = self.consume(exe, publish(gyro))
                    self.assertEqual(got[0], 1.)
                    self.assert_vector(got[5:8], gyro)
                    self.assert_vector(got[8:11], gyro)
                    self.assertAlmostEqual(got[11], gyro[2])
                    self.assertEqual(got[12], 1.)

    def test_nonidentity_body_to_world_with_asymmetric_vector(self):
        cases = ((math.pi / 2, 0., 0.), (0., math.pi / 2, 0.),
                 (0., 0., math.pi / 2), (.7, -.4, .25), (-1.1, .3, -.8))
        for name, exe in self.executables.items():
            for angles in cases:
                for gyro in ((1.25, -2.5, 3.75), (-1.25, 2.5, -3.75)):
                    with self.subTest(adapter=name, angles=angles, gyro=gyro):
                        data = publish(gyro, angles)
                        got = self.consume(exe, data)
                        world = rotate_zyx(gyro, angles)
                        self.assert_vector(got[1:5], data[:4])
                        self.assert_vector(got[5:8], gyro)
                        self.assert_vector(got[8:11], world)
                        self.assertAlmostEqual(got[11], world[2], places=12)

    def test_quaternion_sign_and_normalization_keep_vector_contract(self):
        angles, gyro = (.7, -.4, .25), (1.25, -2.5, 3.75)
        data = publish(gyro, angles)
        for name, exe in self.executables.items():
            for scale in (-1., 3.):
                with self.subTest(adapter=name, quaternion_scale=scale):
                    got = self.consume(exe, [scale * x for x in data[:4]] + data[4:])
                    self.assert_vector(got[8:11], rotate_zyx(gyro, angles))

    def test_short_wire_messages_drop_and_optional_stamp_uses_host_receipt(self):
        data = publish((1., -2., 3.), (.7, -.4, .25))
        for name, exe in self.executables.items():
            for count in range(7):
                with self.subTest(adapter=name, length=count):
                    self.assertEqual(self.consume(exe, data[:count]), [0.])
            for wire in (data[:7], data[:7] + [0.], data[:7] + [float(2**32 - 1)]):
                with self.subTest(adapter=name, length=len(wire), stamp=wire[-1]):
                    got = self.consume(exe, wire)
                    self.assertEqual(got[0], 1.)
                    self.assertEqual(got[12], 1., "Adapter still timestamps receipt, not board sample")


if __name__ == "__main__":
    unittest.main(verbosity=2)
