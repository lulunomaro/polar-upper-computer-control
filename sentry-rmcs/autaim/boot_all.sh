#!/usr/bin/env bash
# =============================================================================
#  boot_all.sh —— 开机一键拉起整条自瞄链（systemd 调用）
#
#  拉起顺序：
#    1) sentry-rmcs 容器（bridge,imu,gimbal）—— 云台默认 enable_output=false，安全
#    2) 等容器就绪
#    3) autoaim_bridge（把自瞄方向转成云台命令）
#  注意：串流(mediamtx+播放页) 已经写进 aa_cam 容器的启动命令里，且
#        aa_cam 是 restart=unless-stopped，所以这里不用管它。
# =============================================================================
set -u
DEPLOY="$HOME/sentry-rmcs-deploy"
CT=sentry-rmcs
WS="source /opt/sentry_ws/install/setup.bash"

echo ">> [1/3] 启动哨兵栈 + 自瞄容器（含串流）"
sed -i 's/^SENTRY_ENABLED=.*/SENTRY_ENABLED=bridge,imu,gimbal/' "$DEPLOY/docker/.env" 2>/dev/null || true
cd "$DEPLOY/docker" && docker compose up -d || true
# 必须显式 start 一次：docker stop 会把容器标记成"用户主动停止"，
# restart=unless-stopped 就不再自动拉起（systemd 的 ExecStop 正是 docker stop）。
# aa_cam 的启动命令里已经包含"串流 + executor"，所以这一条就够了。
docker start aa_cam >/dev/null 2>&1 || true
if [ -f "$DEPLOY/autaim/streamer/mediamtx.yml" ]; then
    # 容器可能由 restart=unless-stopped 提前拉起；重启串流进程才能读取新配置。
    bash "$DEPLOY/autaim/start_streamer_on_nuc.sh" >/dev/null || true
fi

echo ">> [2/3] 等待容器与节点就绪"
for _ in $(seq 1 30); do
    if docker exec "$CT" bash -lc "$WS >/dev/null 2>&1; ros2 node list 2>/dev/null | grep -q gimbal_controller"; then
        break
    fi
    sleep 2
done

echo ">> [3/3] 启动自瞄桥"
docker exec "$CT" pkill -f autoaim_bridge.py >/dev/null 2>&1 || true
docker cp "$DEPLOY/src/sentry_tuner/sentry_tuner/autoaim_bridge.py" "$CT":/tmp/autoaim_bridge.py 2>/dev/null || true
docker exec -d "$CT" bash -lc "$WS && python3 -u /tmp/autoaim_bridge.py > /tmp/autoaim_bridge.log 2>&1"
sleep 3
docker exec "$CT" bash -c 'tail -1 /tmp/autoaim_bridge.log | cut -c1-150' || true
echo ">> 完成：容器 + 桥 + 串流 均已就绪"
