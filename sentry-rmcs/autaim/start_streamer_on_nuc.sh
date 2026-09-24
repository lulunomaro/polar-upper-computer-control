#!/usr/bin/env bash
# 启动 RMCS 自瞄的浏览器串流（mediamtx + 播放页）
#
# 为什么要在容器里跑：
#   RMCS 的 tool/res/start-streamer 用了 Python 3.9+ 语法（tuple[int,int]），
#   而 NUC 宿主机的 python3 是 3.8 -> 直接跑会 TypeError。
#   自瞄容器是 python3.12 + host 网络，端口直接暴露在宿主机上，所以放容器里跑。
#
# 前置（只需做一次）：
#   1) 宿主机执行 RMCS 的 tool/install-server.sh local  -> /opt/autoaim
#   2) 容器内装编码插件：apt-get install -y gstreamer1.0-plugins-ugly
#   3) 自瞄配置 config.yaml 的 visualization.framerate 必须等于 capturer 的 framerate
#
# 用法: bash start_streamer_on_nuc.sh [NUC_IP]
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
IP="${1:-$(hostname -I | awk '{print $1}')}"
# aa_cam 的 /opt/autoaim 不在宿主机 bind mount 中。容器重建后，必须从仓库
# 同步播放页、设置页、API 服务和 MediaMTX 配置，避免网页回退到镜像旧版。
docker cp "$SCRIPT_DIR/streamer/playing.html" aa_cam:/opt/autoaim/res/playing.html
docker cp "$SCRIPT_DIR/streamer/settings.html" aa_cam:/opt/autoaim/res/settings.html
docker cp "$SCRIPT_DIR/streamer/start-streamer" aa_cam:/opt/autoaim/bin/start-streamer
docker cp "$SCRIPT_DIR/streamer/mediamtx.yml" aa_cam:/opt/autoaim/res/mediamtx.yml
docker exec aa_cam pkill -f start-streamer >/dev/null 2>&1 || true
docker exec aa_cam pkill -f "/opt/autoaim/bin/mediamtx" >/dev/null 2>&1 || true
sleep 1
docker exec -d aa_cam bash -lc 'cd / && nohup python3 /opt/autoaim/bin/start-streamer /opt/autoaim > /tmp/autoaim_streamer.log 2>&1'
sleep 6
docker exec aa_cam bash -c 'grep -aE "stream is available|WebRTC|error|Error" /tmp/autoaim_streamer.log | tail -3'
echo "播放页: http://${IP}:18080/autoaim"
