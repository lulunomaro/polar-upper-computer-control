#!/usr/bin/env python3
"""Use the normal viewer on this rig while preventing activation before axis calibration."""
import importlib.machinery
import importlib.util
import os
import json
from pathlib import Path
import urllib.request
import urllib.error

if os.environ.get("ROS_DOMAIN_ID") != "43":
    raise SystemExit("Camera preview requires isolated ROS domain 43")

loader = importlib.machinery.SourceFileLoader("camera_preview_streamer", "/opt/autoaim/bin/start-streamer")
spec = importlib.util.spec_from_loader(loader.name, loader)
streamer = importlib.util.module_from_spec(spec)
loader.exec_module(streamer)
original_set = streamer.autoaim_set


def preview_set(arm):
    if arm:
        try:
            ready = json.loads(Path('/camera_data/current_board/follow_ready.json').read_text())
            if ready.get('board_serial') != 'D4-B14D-9BA6-62BD-82C8-8C87-0F94' or not ready.get('bidirectional_motor_tests_passed'):
                raise ValueError('小云台动作测试尚未通过')
            with urllib.request.urlopen('http://127.0.0.1:18081/state', timeout=2) as response:
                state = json.load(response)
            if not state.get('ready'):
                return False, state.get('reason', '反馈尚未就绪')
        except (OSError, ValueError) as exc:
            return False, str(exc)
        Path('/camera_data/automatic.stop').unlink(missing_ok=True)
        ok, message = original_set(True)
        if ok:
            Path('/tmp/near_fast_frame_diag.trigger').touch()
            return True, '小云台相机跟随已启动；本轮最长10分钟，可随时停止'
        original_set(False)
        return False, message
    Path("/camera_data/automatic.stop").touch()
    return original_set(False)


streamer.autoaim_set = preview_set


def preview_api(self):
    length = int(self.headers.get("Content-Length", 0))
    if not 0 <= length <= 16:
        self._json_response(400, {"ok": False, "armed": False, "message": "请求长度无效"})
        return
    arm = self.rfile.read(length).decode().strip() in ("1", "true")
    ok, message = preview_set(arm)
    self._json_response(200 if ok else 403,
                        {"ok": ok, "armed": bool(arm and ok), "profile": "camera_gimbal", "message": message})


original_get = streamer.AutoAimHandler.do_GET


def axis_response(self, endpoint, payload=None):
    request = urllib.request.Request("http://127.0.0.1:18081/" + endpoint,
        data=payload, headers={"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(request, timeout=5 if endpoint == 'settings' else 2) as response:
            self._json_response(response.status, json.loads(response.read()))
    except urllib.error.HTTPError as exc:
        self._json_response(exc.code, json.loads(exc.read()))
    except (OSError, ValueError):
        self._json_response(503, {"ok": False, "error": "轴标定反馈服务暂不可用，请稍后重试。"})


def axis_action(self):
    try:
        length = int(self.headers.get("Content-Length", "0"))
        if not 0 < length <= 2048 or self.headers.get("Content-Type", "").split(";")[0] != "application/json":
            raise ValueError("请求格式无效。")
        origin = self.headers.get("Origin")
        if origin and origin != "http://" + self.headers.get("Host", ""):
            raise ValueError("只能从本机标定页面提交。")
        axis_response(self, "action", self.rfile.read(length))
    except ValueError as exc:
        self._json_response(400, {"ok": False, "error": str(exc)})

def gimbal_action(self):
    try:
        length = int(self.headers.get('Content-Length', '0'))
        if not 0 < length <= 2048 or self.headers.get('Content-Type', '').split(';')[0] != 'application/json':
            raise ValueError('请求格式无效。')
        origin = self.headers.get('Origin')
        if origin and origin != 'http://' + self.headers.get('Host', ''):
            raise ValueError('请从本云台设置页提交。')
        axis_response(self, 'settings', self.rfile.read(length))
    except ValueError as exc:
        self._json_response(400, {'ok': False, 'message': str(exc)})


def preview_get(self):
    if self.path == '/api/gimbal-settings':
        axis_response(self, 'settings')
        return
    if self.path in ('/autoaim/settings', '/autoaim/settings/'):
        page = (Path(self.root_directory) / 'res/settings.html').read_text(encoding='utf-8')
        panel = Path('/axis_calibration/gimbal_settings_panel.html').read_text(encoding='utf-8')
        page = page.replace('<div class="grid">', '<div class="grid">' + panel, 1)
        page = page.replace('自瞄设置 · 北极熊哨兵', '自瞄设置 · 小云台')
        payload = page.encode('utf-8')
        self.send_response(200)
        self.send_header('Content-Type', 'text/html; charset=utf-8')
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Content-Length', str(len(payload)))
        self.end_headers()
        self.wfile.write(payload)
        return
    if self.path in ("/autoaim/calibration", "/autoaim/calibration/"):
        payload = Path("/axis_calibration/index.html").read_bytes()
        self.send_response(200)
        self.send_header("Content-Type", "text/html; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(payload)))
        self.end_headers()
        self.wfile.write(payload)
        return
    if self.path in ("/api/axis-calibration/state", "/api/axis-calibration/export"):
        axis_response(self, self.path.rsplit("/", 1)[1])
        return
    if self.path == "/api/calibration":
        try:
            status = json.loads(Path("/camera_data/automatic_state.json").read_text())
            status["updated_wall_time_s"] = Path("/camera_data/automatic_state.json").stat().st_mtime
        except (OSError, ValueError):
            status = {"phase": "idle", "running": False}
        self._json_response(200, status)
        return
    if self.path in ("/autoaim", "/autoaim/"):
        page = (Path(self.root_directory) / "res/playing.html").read_text(encoding="utf-8")
        page = page.replace("自瞄串流播放器", "小云台相机跟随")
        page = page.replace('<div class="actions">', '''<section class="panel" aria-live="polite">
<h2>小云台自瞄 079a7fe</h2><p id="calibration-status">正在读取状态</p>
<p>小云台独立配置：倒置补偿、已测机械范围。启动后最长10分钟自动关闭；支持网页停止。</p>
<p><a href="/autoaim/calibration">打开手动轴标定：实时角度 / 中位 / 左右上下范围 →</a></p></section><div class="actions">''', 1)
        page = page.replace('</body>', '''<script>
async function refreshCalibration() {
  try {
    const s = await (await fetch('/api/calibration', {cache: 'no-store'})).json();
    const names = {idle:'待命', yaw:'正在测 yaw', pitch:'正在测 pitch', completed:'采集完成', stopped:'已停止', limited:'双向标定未完成', follow_ready:'两轴已测，跟随待命'};
    document.getElementById('calibration-status').textContent =
      (names[s.phase] || s.phase) + ((s.error || s.message) ? '：' + (s.error || s.message) : '') +
      (s.pid_updated === false && !s.running ? '；PID 尚未自动写入' : '') +
      (s.pid_updated ? '；已固化：' + Object.entries(s.chosen || {}).map(([axis, g]) =>
        axis + ' Kp=' + g.angle_kp + ' / 速度 Kp=' + g.velocity_kp.toFixed(3)).join('，') : '') +
      (s.motor_axes_verified && !s.camera_extrinsic_verified ? '；倒置补偿已启用，完整外参未测' : '');
  } catch (_) { document.getElementById('calibration-status').textContent = '状态暂不可用'; }
}
refreshCalibration(); setInterval(refreshCalibration, 1000);
</script></body>''')
        payload = page.encode("utf-8")
        self.send_response(200)
        self.send_header("Content-Type", "text/html; charset=utf-8")
        self.send_header("Content-Length", str(len(payload)))
        self.end_headers()
        self.wfile.write(payload)
        return
    return original_get(self)


streamer.AutoAimHandler.do_GET = preview_get
streamer.AIM_ARM_SEQUENCE = (("yaw_output_sign", "1.0"), ("pitch_output_sign", "1.0")) + tuple(streamer.AIM_ARM_SEQUENCE)
streamer.AutoAimHandler._POST_ROUTES = dict(streamer.AutoAimHandler._POST_ROUTES)
streamer.AutoAimHandler._POST_ROUTES["/api/autoaim"] = preview_api
streamer.AutoAimHandler._POST_ROUTES["/api/axis-calibration/action"] = axis_action
streamer.AutoAimHandler._POST_ROUTES['/api/gimbal-settings'] = gimbal_action
if __name__ == "__main__":
    streamer.sync_tracking_mode("single")
    raise SystemExit(streamer.main())
