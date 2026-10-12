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
        return False, "小云台当前仅视觉预览：电机方向和相机坐标尚未标定，输出未开启"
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
                        {"ok": ok, "armed": False, "profile": "camera_gimbal", "message": message})


original_get = streamer.AutoAimHandler.do_GET


def axis_response(self, endpoint, payload=None):
    request = urllib.request.Request("http://127.0.0.1:18081/" + endpoint,
        data=payload, headers={"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(request, timeout=2) as response:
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


def preview_get(self):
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
        page = page.replace("自瞄串流播放器", "小云台预览：轴标定中")
        page = page.replace("启动自瞄", "待轴标定")
        page = page.replace('<div class="actions">', '''<section class="panel" aria-live="polite">
<h2>小云台自瞄 079a7fe</h2><p id="calibration-status">正在读取状态</p>
<p>当前 C 板倒置，坐标待标定；云台输出关闭。支持在设置页热切换追踪模式。</p>
<p><a href="/autoaim/calibration">打开手动轴标定：实时角度 / 中位 / 左右上下范围 →</a></p></section><div class="actions">''', 1)
        page = page.replace('</body>', '''<script>
async function refreshCalibration() {
  try {
    const s = await (await fetch('/api/calibration', {cache: 'no-store'})).json();
    const names = {idle:'待命', yaw:'正在测 yaw', pitch:'正在测 pitch', completed:'采集完成', stopped:'已停止', limited:'双向标定未完成'};
    document.getElementById('calibration-status').textContent =
      (names[s.phase] || s.phase) + ((s.error || s.message) ? '：' + (s.error || s.message) : '') +
      (s.pid_updated === false && !s.running ? '；PID 尚未自动写入' : '') +
      (s.pid_updated ? '；已固化：' + Object.entries(s.chosen || {}).map(([axis, g]) =>
        axis + ' Kp=' + g.angle_kp + ' / 速度 Kp=' + g.velocity_kp.toFixed(3)).join('，') : '') +
      (s.pid_updated && !s.calibration_complete ? '；其余轴未通过验证' : '');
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
streamer.AutoAimHandler._POST_ROUTES = dict(streamer.AutoAimHandler._POST_ROUTES)
streamer.AutoAimHandler._POST_ROUTES["/api/autoaim"] = preview_api
streamer.AutoAimHandler._POST_ROUTES["/api/axis-calibration/action"] = axis_action
if __name__ == "__main__":
    streamer.sync_tracking_mode("single")
    raise SystemExit(streamer.main())
