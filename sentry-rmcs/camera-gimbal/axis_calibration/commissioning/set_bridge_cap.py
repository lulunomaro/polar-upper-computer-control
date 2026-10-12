"""Update only the isolated saved rig's bridge limit; never enables output."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import tempfile
import yaml
from model import SERIAL

def atomic_write(path, text):
    fd, temporary = tempfile.mkstemp(prefix='.cap-', dir=path.parent)
    try:
        with os.fdopen(fd, 'w', encoding='utf-8') as stream:
            stream.write(text)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, path)
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)

parser = argparse.ArgumentParser()
parser.add_argument('--bridge-only', action='store_true', help='preserve user gains and speed settings')
args = parser.parse_args()
root = Path('/data/current_board/axis_calibration')
meta = json.loads((root / 'axis_calibration.json').read_text())
path = root / 'current_board.calibrated.yaml'
raw = path.read_bytes()
assert meta['board_serial'] == SERIAL
assert hashlib.sha256(raw).hexdigest() == meta['controller_config_sha256']
config = yaml.safe_load(raw)
assert config['sentry_bridge']['ros__parameters']['board_serial'] == SERIAL
assert config['gimbal_controller']['ros__parameters']['enable_output'] is False
assert config['gimbal_controller']['ros__parameters']['yaw_output_sign'] == 0
assert config['gimbal_controller']['ros__parameters']['pitch_output_sign'] == 0
config['sentry_bridge']['ros__parameters']['motor_command_torque_limit'] = 2.223
template = yaml.safe_load(Path('/template.yaml').read_text())
tested = ('max_gimbal_torque', 'max_torque_slew_nm_s', 'yaw_max_torque_slew_nm_s',
          'rc_yaw_angle_max_out', 'max_abs_feedback_vel', 'yaw_angle_kp', 'pitch_angle_kp',
          'yaw_angle_max_out', 'pitch_angle_max_out', 'yaw_velocity_kp', 'pitch_velocity_kp',
          'yaw_velocity_ki', 'pitch_velocity_ki', 'yaw_velocity_max_out', 'pitch_velocity_max_out',
          'yaw_velocity_max_iout', 'pitch_velocity_max_iout', 'camera_output_lease_sec')
for key in (() if args.bridge_only else tested):
    config['gimbal_controller']['ros__parameters'][key] = template['gimbal_controller']['ros__parameters'][key]
text = yaml.safe_dump(config, allow_unicode=True, sort_keys=False)
meta['controller_config_sha256'] = hashlib.sha256(text.encode()).hexdigest()
meta['commissioning_bridge_limit_equivalent'] = 2.223
atomic_write(path, text)
atomic_write(root / 'axis_calibration.json', json.dumps(meta, ensure_ascii=False, indent=2) + '\n')
print('Updated camera-only bridge permission to 2.223; output remains disabled')
