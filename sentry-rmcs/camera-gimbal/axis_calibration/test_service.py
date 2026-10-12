"""Loopback API with simulated feedback and temporary files; no ROS init/node."""
import hashlib
import json
from pathlib import Path
import tempfile
import threading
import unittest
import urllib.request
import urllib.error

try:
    import service
except ImportError:
    service = None

import test_model


@unittest.skipIf(service is None, "Requires installed ROS message types; run in NUC container")
class SaveAPIContract(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory(prefix="axis-calibration-api-")
        root = Path(self.temporary.name)
        self.fixture = test_model.ManualCalibrationTest()
        self.fixture.setUp()
        service.CAL = self.fixture.c
        service.DATA = root / "current_board/axis_calibration"
        service.TEMPLATE = root / "template.yaml"
        service.TEMPLATE.write_text(
            'sentry_bridge:\n  ros__parameters:\n    board_serial: ' + service.SERIAL +
            '\ngimbal_controller:\n  ros__parameters:\n    enable_output: false\n', encoding="utf-8")
        service.LAST_SAVED = None
        self.server = service.ThreadingHTTPServer(("127.0.0.1", 0), service.API)
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join()
        self.temporary.cleanup()

    def save(self):
        body = json.dumps({"operation": "save", "revision": service.CAL.revision}).encode()
        request = urllib.request.Request(
            f"http://127.0.0.1:{self.server.server_port}/action", data=body,
            headers={"Content-Type": "application/json"})
        try:
            with urllib.request.urlopen(request) as response:
                return response.status, json.load(response)
        except urllib.error.HTTPError as error:
            return error.code, json.load(error)

    def test_save_persists_matching_config_with_zero_output_and_unchanged_drive_status(self):
        for direction, yaw, pitch in (("left", 4330, 2048), ("right", 3862, 2048),
                                      ("up", 4096, 1814), ("down", 4096, 2282)):
            self.fixture.record(direction, yaw, pitch)
        code, response = self.save()
        self.assertEqual(code, 200, response)
        content = (service.DATA / "current_board.calibrated.yaml").read_bytes()
        saved = json.loads((service.DATA / "axis_calibration.json").read_text())
        self.assertEqual(hashlib.sha256(content).hexdigest(), saved["controller_config_sha256"])
        params = service.yaml.safe_load(content)["gimbal_controller"]["ros__parameters"]
        self.assertFalse(params["enable_output"])
        self.assertEqual(params["yaw_output_sign"], 0.0)
        self.assertEqual(params["pitch_output_sign"], 0.0)
        self.assertFalse(saved["motor_drive_direction_verified"])
        self.assertTrue((service.DATA / "draft.json").is_file())

    def test_partial_calibration_does_not_write_controller_configuration(self):
        code, response = self.save()
        self.assertEqual(code, 409, response)
        self.assertFalse((service.DATA / "current_board.calibrated.yaml").exists())

    def test_wrong_template_board_does_not_write_controller_configuration(self):
        for direction, yaw, pitch in (("left", 4330, 2048), ("right", 3862, 2048),
                                      ("up", 4096, 1814), ("down", 4096, 2282)):
            self.fixture.record(direction, yaw, pitch)
        service.TEMPLATE.write_text('sentry_bridge:\n  ros__parameters:\n    board_serial: wrong\n')
        code, response = self.save()
        self.assertEqual(code, 409, response)
        self.assertFalse((service.DATA / "current_board.calibrated.yaml").exists())
