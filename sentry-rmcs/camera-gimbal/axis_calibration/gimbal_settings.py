"""Scoped camera-gimbal settings. Changes limits only; never enables output."""
import hashlib
import json
import math
from pathlib import Path
import uuid
import yaml
from model import SERIAL

NAMES = ('max_gimbal_torque', 'yaw_angle_max_out', 'pitch_angle_max_out',
         'yaw_velocity_max_out', 'pitch_velocity_max_out', 'rc_yaw_angle_max_out', 'max_abs_feedback_vel')

def validate(values, maximum=2.223):
    if not isinstance(values, dict) or set(values) != {'max_torque', 'yaw_speed', 'pitch_speed'}:
        raise ValueError('请提交出力上限和两轴转速，不接受其他控制字段。')
    limits = {'max_torque': (.02, min(2.223, maximum)), 'yaw_speed': (.05, 33.51), 'pitch_speed': (.05, 33.51)}
    result = {}
    for key, value in values.items():
        low, high = limits[key]
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or not low <= value <= high:
            raise ValueError(f'{key} 须在 {low:g}–{high:g} 内。')
        result[key] = float(value)
    return result

class RPC:
    def __init__(self):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        self.node = rclpy.create_node('camera_settings_' + uuid.uuid4().hex[:8])
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)

    def call(self, kind, node_name, request):
        client = self.node.create_client(kind, '/' + node_name + '/' + ('get_parameters' if kind.__name__ == 'GetParameters' else 'set_parameters_atomically'))
        try:
            if not client.wait_for_service(timeout_sec=1.):
                raise RuntimeError('控制器参数服务不可用。')
            future = client.call_async(request)
            self.executor.spin_until_future_complete(future, timeout_sec=1.)
            if not future.done() or future.result() is None:
                raise RuntimeError('控制器响应超时。')
            return future.result()
        finally:
            self.node.destroy_client(client)

    def get(self, node_name, names):
        from rcl_interfaces.srv import GetParameters
        from rcl_interfaces.msg import Parameter as Message
        from rclpy.parameter import Parameter
        response = self.call(GetParameters, node_name, GetParameters.Request(names=list(names)))
        return dict((name, Parameter.from_parameter_msg(Message(name=name, value=value)).value)
                    for name, value in zip(names, response.values))

    def set(self, values):
        from rcl_interfaces.srv import SetParametersAtomically
        from rclpy.parameter import Parameter
        request = SetParametersAtomically.Request(parameters=[Parameter(name, value=value).to_parameter_msg() for name, value in values.items()])
        result = self.call(SetParametersAtomically, 'gimbal_controller', request).result
        if not result.successful:
            raise RuntimeError('参数未接受：' + result.reason)

    def close(self):
        self.executor.remove_node(self.node)
        self.node.destroy_node()
        self.executor.shutdown()

class Settings:
    def __init__(self, directory, atomic_write, rpc_factory=RPC):
        self.directory = Path(directory)
        self.write = atomic_write
        self.rpc_factory = rpc_factory

    def check_profile(self, rpc):
        bridge = rpc.get('sentry_bridge', ('board_serial', 'motor_layout', 'motor_command_torque_limit'))
        control = rpc.get('gimbal_controller', ('angle_feedback_source', 'yaw_travel_limit_enabled', 'bench_init_at_current_position'))
        if bridge['board_serial'] != SERIAL or bridge['motor_layout'] != 'camera_gimbal' or control['angle_feedback_source'] != 'motor' or not control['yaw_travel_limit_enabled'] or not control['bench_init_at_current_position']:
            raise ValueError('当前不是这套独立小云台配置，未修改。')
        maximum = bridge['motor_command_torque_limit']
        if not isinstance(maximum, (int, float)) or not math.isfinite(maximum) or not .02 <= maximum <= 2.223:
            raise ValueError('小云台出力权限不匹配，未修改。')
        return maximum

    @staticmethod
    def display(runtime, maximum):
        return dict(ok=True, max_torque=runtime['max_gimbal_torque'], yaw_speed=runtime['yaw_angle_max_out'],
            pitch_speed=runtime['pitch_angle_max_out'], torque_max=min(2.223, maximum), torque_min=.02,
            speed_min=.05, speed_max=33.51, units='drive_equivalent_and_rad_per_sec', board_serial=SERIAL)

    def read(self):
        rpc = self.rpc_factory()
        try:
            maximum = self.check_profile(rpc)
            return self.display(rpc.get('gimbal_controller', NAMES), maximum)
        finally:
            rpc.close()

    def apply(self, values):
        validate(values)
        rpc = self.rpc_factory()
        applied = False
        config_written = False
        old = None
        try:
            maximum = self.check_profile(rpc)
            data = validate(values, maximum)
            path = self.directory / 'current_board.calibrated.yaml'
            meta_path = self.directory / 'axis_calibration.json'
            raw = path.read_bytes()
            old_meta = meta_path.read_text(encoding='utf-8')
            meta = json.loads(old_meta)
            if meta['board_serial'] != SERIAL or hashlib.sha256(raw).hexdigest() != meta['controller_config_sha256']:
                raise ValueError('保存配置校验失败，未修改。')
            config = yaml.safe_load(raw)
            if config['sentry_bridge']['ros__parameters']['board_serial'] != SERIAL:
                raise ValueError('保存配置不是当前小云台。')
            old = rpc.get('gimbal_controller', NAMES)
            changes = dict(max_gimbal_torque=data['max_torque'],
                yaw_velocity_max_out=data['max_torque'], pitch_velocity_max_out=data['max_torque'],
                yaw_angle_max_out=data['yaw_speed'], rc_yaw_angle_max_out=data['yaw_speed'],
                pitch_angle_max_out=data['pitch_speed'],
                max_abs_feedback_vel=max(.8, 1.5 * max(data['yaw_speed'], data['pitch_speed'])))
            # Callback rejection or a response timeout can follow partial native mutation.
            # Roll back whenever a write was attempted, not only after an acknowledgement.
            applied = True
            rpc.set(changes)
            config['gimbal_controller']['ros__parameters'].update(changes)
            # Persistent startup state is always disabled, even when adjusted live.
            config['gimbal_controller']['ros__parameters'].update(enable_output=False, yaw_output_sign=0., pitch_output_sign=0.)
            text = yaml.safe_dump(config, allow_unicode=True, sort_keys=False)
            meta['controller_config_sha256'] = hashlib.sha256(text.encode()).hexdigest()
            meta['gimbal_settings'] = data
            self.write(path, text)
            config_written = True
            self.write(meta_path, json.dumps(meta, ensure_ascii=False, indent=2) + '\n')
            return {**self.display(changes, maximum), 'saved': True, 'message': '已热更新并保存；输出开关保持原状态。'}
        except Exception as error:
            restore_error = None
            if config_written:
                try:
                    self.write(path, raw.decode('utf-8'))
                    self.write(meta_path, old_meta)
                except Exception as failure:
                    restore_error = failure
            if applied and old is not None:
                try:
                    rpc.set(old)
                except Exception:
                    rpc.set({'enable_output': False})
            if restore_error is not None:
                rpc.set({'enable_output': False})
                raise RuntimeError('保存失败且文件恢复失败，输出已关闭，请修复存储后重试。') from error
            raise
        finally:
            rpc.close()
