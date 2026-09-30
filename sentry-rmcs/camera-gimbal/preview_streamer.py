#!/usr/bin/env python3
"""Use the normal viewer on this rig while preventing activation before axis calibration."""
import importlib.machinery
import importlib.util
import os
from pathlib import Path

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


def preview_get(self):
    if self.path in ("/autoaim", "/autoaim/"):
        page = (Path(self.root_directory) / "res/playing.html").read_text(encoding="utf-8")
        page = page.replace("自瞄串流播放器", "小云台预览：轴标定中")
        page = page.replace("启动自瞄", "待轴标定")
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
streamer.StreamServer.watch_tracking_mode = lambda self: self.shutdown_event.wait()
# There is deliberately no sentry autoaim bridge / ballistic offset store on this rig.
def settings_unavailable():
    raise ValueError("小云台预览未连接弹道参数；哨兵配置保持独立")


streamer.aim_settings_state = settings_unavailable
if __name__ == "__main__":
    streamer.sync_tracking_mode("single")
    raise SystemExit(streamer.main())
