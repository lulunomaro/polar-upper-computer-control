"""Non-actuating regression tests: actual node callbacks, all I/O/model imports stubbed.

Run with: python -m unittest discover -s tests -p test_twin_fail_closed.py -v
"""
import ast
import importlib.util
import json
import math
from pathlib import Path
import sys
import tempfile
import types
import unittest
from unittest.mock import Mock, patch


ROOT = Path(__file__).resolve().parents[1]


class FakeNode:
    def __init__(self, name):
        self.publisher = Mock()
        self.log = Mock()

    def create_subscription(self, *args):
        pass

    def create_publisher(self, *args):
        return self.publisher

    def create_timer(self, *args):
        pass

    def get_logger(self):
        return self.log

    def get_clock(self):
        return types.SimpleNamespace(now=lambda: types.SimpleNamespace(
            nanoseconds=1_000_000_000, to_msg=lambda: None))

    def destroy_node(self):
        pass


def module(name, **attrs):
    result = types.ModuleType(name)
    result.__dict__.update(attrs)
    return result


def config(enabled=True):
    return {'shadow_mode': {'enabled': enabled}, 'topics': {
        'gimbal_state': 'gimbal', 'njust_geometry': 'geometry',
        'ros_autoaim_out': 'traditional', 'command': 'command'}, 'rates_hz': {'rl': 50}}


def load_node():
    command = types.SimpleNamespace(yaw_ref=0.0, pitch_ref=0.0, tracking=False, fire=False, telemetry={})
    loop = Mock()
    loop.tick.return_value = command
    ros = module('rclpy', init=Mock(), spin=Mock(), shutdown=Mock())
    deps = {
        'numpy': module('numpy'),
        'rclpy': ros,
        'rclpy.node': module('rclpy.node', Node=FakeNode),
        'rclpy.qos': module('rclpy.qos', qos_profile_sensor_data=object()),
        'sentry_msgs': module('sentry_msgs'),
        'sentry_msgs.msg': module('sentry_msgs.msg', GimbalState=object,
            SentryCommand=lambda: types.SimpleNamespace(header=types.SimpleNamespace())),
        'std_msgs': module('std_msgs'),
        'std_msgs.msg': module('std_msgs.msg', Float64MultiArray=object),
        'common': module('common'),
        'common.config': module('common.config', load_config=Mock(return_value=config())),
        'deployment': module('deployment'),
        'deployment.autoaim_loop': module('deployment.autoaim_loop', AutoAimLoop=Mock(return_value=loop)),
        'deployment.njust_frame': module('deployment.njust_frame', parse_frame=Mock()),
        'deployment.pnp_bridge': module('deployment.pnp_bridge', PnpActorBridge=Mock(),
            command_to_shadow_fields=Mock(return_value={})),
        'sim2real': module('sim2real'),
        'sim2real.autoaim_tuning': module('sim2real.autoaim_tuning', deployment_field_tuning=Mock()),
        'deployment.shadow_mode': module('deployment.shadow_mode', ShadowLogger=Mock(),
            ShadowRecord=lambda **fields: fields),
    }
    spec = importlib.util.spec_from_file_location('isolated_twin', ROOT / 'nuc_bringup/rl_autoaim_node_twin.py')
    loaded = importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules, deps), patch.object(sys, 'path', list(sys.path)):
        spec.loader.exec_module(loaded)
    return loaded, loop


class TwinFailClosedTests(unittest.TestCase):
    def setUp(self):
        self.node_module, self.loop = load_node()

    def test_shadow_config_true_never_publishes_even_with_false_argument(self):
        node = self.node_module.TwinAutoAimNode('unused.onnx', config=config(), shadow=False)
        node._tick()
        self.assertTrue(node.shadow)
        node.publisher.publish.assert_not_called()

    def test_missing_or_malformed_shadow_config_is_fail_closed(self):
        for section in (None, {}, [], 'false', {'enabled': 'false'}, {'enabled': 0}, {'enabled': None}):
            with self.subTest(section=section):
                cfg = config()
                cfg['shadow_mode'] = section
                node = self.node_module.TwinAutoAimNode('unused.onnx', config=cfg)
                node._tick()
                self.assertTrue(node.shadow)
                node.publisher.publish.assert_not_called()
        cfg = config()
        del cfg['shadow_mode']
        self.assertTrue(self.node_module.shadow_enabled(cfg))

    def test_explicit_cli_shadow_cannot_be_disabled_by_configuration(self):
        node = self.node_module.TwinAutoAimNode('unused.onnx', config=config(False), shadow=True)
        node._tick()
        node.publisher.publish.assert_not_called()

    def test_stop_latches_publication_inhibit_after_file_removal(self):
        with tempfile.TemporaryDirectory() as directory:
            stop = Path(directory) / 'stop'
            node = self.node_module.TwinAutoAimNode('unused.onnx', config=config(False), stop_file=str(stop))
            stop.touch()
            node._tick()
            stop.unlink()
            node._tick()
            self.loop.halt.assert_called_once()
            self.loop.tick.assert_not_called()
            node.publisher.publish.assert_not_called()

    def test_shadow_startup_and_hold_use_real_schema_and_logger(self):
        # Import the dependency-free recorder, and only the mapper AST from the bridge:
        # no model loader, solver, or inference code is imported or executed.
        name = 'isolated_shadow_mode'
        spec = importlib.util.spec_from_file_location(name, ROOT / 'deployment/shadow_mode.py')
        recorder = importlib.util.module_from_spec(spec)
        with patch.dict(sys.modules, {name: recorder}):
            spec.loader.exec_module(recorder)
        import numpy as np
        tree = ast.parse((ROOT / 'deployment/pnp_bridge.py').read_text())
        mapper = next(n for n in tree.body if isinstance(n, ast.FunctionDef)
                      and n.name == 'command_to_shadow_fields')
        namespace = {'np': np, 'math': math}
        code = ast.Module(body=[ast.ImportFrom(module='__future__',
            names=[ast.alias(name='annotations')], level=0), mapper], type_ignores=[])
        exec(compile(ast.fix_missing_locations(code), '<actual shadow mapper>', 'exec'), namespace)
        self.node_module.command_to_shadow_fields = namespace['command_to_shadow_fields']
        self.node_module.ShadowRecord = recorder.ShadowRecord
        with tempfile.TemporaryDirectory() as directory:
            logfile = Path(directory) / 'shadow.jsonl'
            with recorder.ShadowLogger(logfile, flush_every=1) as logger:
                node = self.node_module.TwinAutoAimNode('unused.onnx', config=config(), logger=logger)
                node.bridge = object()  # deliberately has no last_sample/last_command
                node._tick()  # startup hold must log without AttributeError
                sample = types.SimpleNamespace(position=(1.0, 2.0, 3.0), armor_yaw=0.1, confidence=0.8)
                raw = types.SimpleNamespace(yaw_ref=0.3, pitch_ref=0.2, fire=True,
                    delta=(0.1, 0.2, 0.3), obs=[0.0] * 8, hit_point=(1.0, 2.0, 3.0))
                self.loop.tick.return_value = types.SimpleNamespace(yaw_ref=0.01, pitch_ref=0.02,
                    fire=False, tracking=False, telemetry={'shadow_sample': sample, 'shadow_command': raw})
                node._tick()  # exercise mapper but log final inhibited output
                self.loop.tick.return_value = types.SimpleNamespace(yaw_ref=0.01, pitch_ref=0.02,
                    fire=False, tracking=False, telemetry={})
                node._tick()  # later hold must not reuse sample, delta, or fire
            rows = [json.loads(line) for line in logfile.read_text().splitlines()]
            self.assertEqual(len(rows), 3)
            for row in (rows[0], rows[2]):
                self.assertFalse(row['rl_fire'])
                self.assertEqual(row['pnp_confidence'], 0.0)
                self.assertTrue(math.isnan(row['pnp_x']))
                self.assertTrue(math.isnan(row['rl_dx']))
                self.assertTrue(math.isnan(row['rl_hit_x']))
            self.assertEqual(rows[1]['pnp_x'], 1.0)
            self.assertEqual(rows[1]['rl_dx'], 0.1)
            self.assertEqual(rows[1]['rl_yaw'], 0.01)
            self.assertEqual(rows[1]['rl_pitch'], 0.02)
            self.assertFalse(rows[1]['rl_fire'])
            node.publisher.publish.assert_not_called()

    def test_main_honors_shadow_configuration_and_initializes_logger(self):
        self.node_module.main([])
        self.node_module.ShadowLogger.assert_called_once()
        self.node_module.ShadowLogger.return_value.close.assert_called_once()


if __name__ == '__main__':
    unittest.main()
