import hashlib
import json
import math
from pathlib import Path
import tempfile
import unittest
import yaml
from gimbal_settings import Settings, NAMES, validate
from model import SERIAL

class MockRPC:
    def __init__(self):
        self.bridge = dict(board_serial=SERIAL, motor_layout='camera_gimbal', motor_command_torque_limit=.12)
        self.values = dict(zip(NAMES, (.1, .4, .4, .1, .1, .4, .8)))
        self.values.update(angle_feedback_source='motor', yaw_travel_limit_enabled=True, enable_output=True)
        self.calls=[]
    def get(self, node, names):
        values=self.bridge if node=='sentry_bridge' else self.values
        return {name:values[name] for name in names}
    def set(self, values): self.calls.append(values.copy());self.values.update(values)
    def close(self): pass

class SettingsTests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory()
        self.root=Path(self.tmp.name)
        self.rpc=MockRPC()
        config={'sentry_bridge':{'ros__parameters':{'board_serial':SERIAL}},
                'gimbal_controller':{'ros__parameters':{'enable_output':False,'yaw_output_sign':0.,'pitch_output_sign':0.,
                    'yaw_mid':-2.1,'pitch_mid':-1.2,'yaw_lower_limit':-.75,'yaw_upper_limit':.75}}}
        raw=yaml.safe_dump(config).encode()
        (self.root/'current_board.calibrated.yaml').write_bytes(raw)
        (self.root/'axis_calibration.json').write_text(json.dumps({'board_serial':SERIAL,'controller_config_sha256':hashlib.sha256(raw).hexdigest()}))
        self.store=Settings(self.root, lambda path,text:path.write_text(text,encoding='utf-8'),lambda:self.rpc)
    def tearDown(self):self.tmp.cleanup()
    def test_live_apply_persists_exact_hash_without_changing_output_or_mechanical_reference(self):
        result=self.store.apply(dict(max_torque=.12,yaw_speed=.8,pitch_speed=.6))
        self.assertTrue(result['saved'])
        self.assertTrue(self.rpc.values['enable_output'])
        self.assertFalse(any('enable_output' in call for call in self.rpc.calls))
        raw=(self.root/'current_board.calibrated.yaml').read_bytes()
        meta=json.loads((self.root/'axis_calibration.json').read_text())
        self.assertEqual(hashlib.sha256(raw).hexdigest(),meta['controller_config_sha256'])
        saved=yaml.safe_load(raw)['gimbal_controller']['ros__parameters']
        self.assertFalse(saved['enable_output'])
        self.assertEqual(saved['yaw_output_sign'],0.)
        self.assertEqual(saved['yaw_mid'],-2.1)
        self.assertEqual(saved['yaw_velocity_max_out'],.12)
        self.assertAlmostEqual(saved['max_abs_feedback_vel'],1.2)
    def test_nonfinite_boolean_unknown_fields_and_outside_limits_are_rejected(self):
        for invalid in (math.nan,math.inf,True,-.1,.13):
            with self.assertRaises(ValueError):validate(dict(max_torque=invalid,yaw_speed=.8,pitch_speed=.8))
        with self.assertRaises(ValueError):validate(dict(max_torque=.1,yaw_speed=2.2,pitch_speed=.8))
        with self.assertRaises(ValueError):validate(dict(max_torque=.1,yaw_speed=.8,pitch_speed=.8,enable_output=True))
        self.assertEqual(self.rpc.calls,[])
    def test_actual_bridge_permission_is_enforced(self):
        self.rpc.bridge['motor_command_torque_limit']=.1
        with self.assertRaises(ValueError):self.store.apply(dict(max_torque=.12,yaw_speed=.8,pitch_speed=.8))
        self.assertEqual(self.rpc.calls,[])
    def test_wrong_board_is_rejected_before_mutation(self):
        self.rpc.bridge['board_serial']='other'
        with self.assertRaises(ValueError):self.store.apply(dict(max_torque=.1,yaw_speed=.8,pitch_speed=.8))
        self.assertEqual(self.rpc.calls,[])
    def test_failed_persistence_restores_runtime_limits(self):
        original=self.rpc.get('gimbal_controller',NAMES)
        def fail(path,text):raise OSError('disk unavailable')
        self.store.write=fail
        with self.assertRaises(OSError):self.store.apply(dict(max_torque=.12,yaw_speed=.8,pitch_speed=.6))
        self.assertEqual(self.rpc.get('gimbal_controller',NAMES),original)
        self.assertTrue(self.rpc.values['enable_output'])
    def test_tampered_saved_hash_is_rejected_before_live_change(self):
        (self.root/'current_board.calibrated.yaml').write_text('tampered')
        with self.assertRaises(ValueError):self.store.apply(dict(max_torque=.1,yaw_speed=.8,pitch_speed=.8))
        self.assertEqual(self.rpc.calls,[])

    def test_metadata_save_failure_restores_both_files_and_runtime(self):
        config_path=self.root/'current_board.calibrated.yaml'
        meta_path=self.root/'axis_calibration.json'
        original_config=config_path.read_bytes()
        original_meta=meta_path.read_bytes()
        original=self.rpc.get('gimbal_controller',NAMES)
        calls=0
        def fail_second_write(path,text):
            nonlocal calls
            calls+=1
            if calls==2:raise OSError('metadata write failed')
            path.write_text(text,encoding='utf-8')
        self.store.write=fail_second_write
        with self.assertRaises(OSError):self.store.apply(dict(max_torque=.12,yaw_speed=.8,pitch_speed=.6))
        self.assertEqual(config_path.read_bytes(),original_config)
        self.assertEqual(meta_path.read_bytes(),original_meta)
        self.assertEqual(self.rpc.get('gimbal_controller',NAMES),original)
        self.assertTrue(self.rpc.values['enable_output'])

if __name__=='__main__':unittest.main()
