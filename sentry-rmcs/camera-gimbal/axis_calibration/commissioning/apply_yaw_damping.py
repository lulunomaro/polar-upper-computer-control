"""Apply an offline-derived yaw damping candidate to this rig, with output off."""
import hashlib
import json
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import rclpy
import yaml
from gimbal_settings import RPC, Settings
from service import atomic_write
from model import SERIAL

def main():
    rclpy.init()
    rpc = RPC()
    root = Path('/data/current_board/axis_calibration')
    path, meta_path = root/'current_board.calibrated.yaml', root/'axis_calibration.json'
    patch = {'yaw_angle_kp': 2.0, 'yaw_velocity_kp': 0.16}
    attempted = written = False
    try:
        Settings(root, atomic_write).check_profile(rpc)
        old = rpc.get('gimbal_controller', tuple(patch))
        if rpc.get('gimbal_controller', ('enable_output',))['enable_output']:
            raise RuntimeError('Candidate applies only with output disabled')
        raw, old_meta = path.read_bytes(), meta_path.read_text()
        meta = json.loads(old_meta)
        if meta['board_serial'] != SERIAL or hashlib.sha256(raw).hexdigest() != meta['controller_config_sha256']:
            raise RuntimeError('Calibration identity/hash does not match')
        config = yaml.safe_load(raw)
        control = config['gimbal_controller']['ros__parameters']
        if control['enable_output'] or control['yaw_output_sign'] or control['pitch_output_sign']:
            raise RuntimeError('Persistent startup configuration is not disabled')
        attempted = True
        rpc.set(patch)
        control.update(patch)
        text = yaml.safe_dump(config, allow_unicode=True, sort_keys=False)
        meta['controller_config_sha256'] = hashlib.sha256(text.encode()).hexdigest()
        meta['yaw_damping_candidate'] = dict(parameters=patch, previous_parameters=old,
            evidence='2026-10-13 stationary-board yaw oscillation about 3.82 Hz',
            physical_retest_completed=False)
        atomic_write(path, text)
        written = True
        atomic_write(meta_path, json.dumps(meta, ensure_ascii=False, indent=2)+'\n')
        assert rpc.get('gimbal_controller', tuple(patch)) == patch
        print(json.dumps({'saved':True, 'parameters':patch, 'output_enabled':False,
                          'physical_retest_completed':False}))
    except Exception:
        try:
            if attempted: rpc.set(old)
            if written:
                atomic_write(path, raw.decode('utf-8'))
                atomic_write(meta_path, old_meta)
        except Exception:
            rpc.set({'enable_output':False})
        raise
    finally:
        rpc.close()
        rclpy.try_shutdown()

if __name__ == '__main__':main()
