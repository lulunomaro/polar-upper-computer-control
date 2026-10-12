#!/usr/bin/env bash
# =============================================================================
#  boot_all.sh —— 开机一键拉起整条自瞄链（systemd 调用）
#
#  拉起顺序：
#    1) sentry-rmcs 容器（bridge,imu,gimbal）—— 云台默认 enable_output=false，安全
#    2) 等容器就绪
#    3) autoaim_bridge（把自瞄方向转成云台命令）
#  注意：aa_cam 会随容器启动，但播放页与控制接口需要从宿主机仓库同步。
# =============================================================================
set -u
DEPLOY="$HOME/sentry-rmcs-deploy"
CT=sentry-rmcs
WS="source /opt/sentry_ws/install/setup.bash"

# The camera rig has its own CAN layout and low-output profile. Never select its
# board with the sentry's empty-serial fallback after a reboot.
for usb_device in /sys/bus/usb/devices/*; do
    if [ -r "$usb_device/serial" ]; then
      case "$(cat "$usb_device/serial")" in
       D4-484B-453B-39C3-DDB8-D4F9-A11E|D4-B14D-9BA6-62BD-82C8-8C87-0F94)
        docker stop aa_cam sentry-rmcs >/dev/null 2>&1 || true
        echo "Camera-gimbal board connected: sentry startup refused. Use its matching isolated camera-gimbal profile." >&2
        exit 1 ;;
      esac
    fi
done

echo ">> [1/3] 启动哨兵栈 + 自瞄容器（含串流）"
sed -i 's/^SENTRY_ENABLED=.*/SENTRY_ENABLED=bridge,imu,gimbal/' "$DEPLOY/docker/.env" 2>/dev/null || true
cd "$DEPLOY/docker" && docker compose up -d || true
# 必须显式 start 一次：docker stop 会把容器标记成"用户主动停止"，
# restart=unless-stopped 就不再自动拉起（systemd 的 ExecStop 正是 docker stop）。
# aa_cam 的启动命令里已经包含"串流 + executor"，所以这一条就够了。
docker start aa_cam >/dev/null 2>&1 || true
# aa_cam 的文件系统不由宿主机 bind mount；容器重建会丢掉调好的 tracker 配置。
# 只在内容变化时复制并重启，避免每次开机都无谓打断相机。
if [ -f "$DEPLOY/autaim/autoaim_config.yaml" ]; then
    desired=$(sha256sum "$DEPLOY/autaim/autoaim_config.yaml" | cut -d' ' -f1)
    current=$(docker exec aa_cam sha256sum /ws/install/share/rmcs_auto_aim_v2/config.yaml \
        2>/dev/null | cut -d' ' -f1)
    if [ "$desired" != "$current" ]; then
        if docker cp "$DEPLOY/autaim/autoaim_config.yaml" \
                aa_cam:/ws/install/share/rmcs_auto_aim_v2/config.yaml && \
           docker cp "$DEPLOY/autaim/autoaim_config.yaml" \
                aa_cam:/ws/src/rmcs_auto_aim_v2/config/config.yaml; then
            docker restart aa_cam >/dev/null
        else
            echo "警告：aa_cam tracker 配置复制失败" >&2
        fi
    fi
fi
if [ -d "$DEPLOY/autaim/overrides/src" ]; then
    if ! bash "$DEPLOY/autaim/sync_autoaim_overrides_on_nuc.sh"; then
        echo "警告：aa_cam 源码覆盖集编译失败，未自动启用新版本" >&2
    fi
fi
if [ -f "$DEPLOY/autaim/streamer/mediamtx.yml" ]; then
    # 容器可能由 restart=unless-stopped 提前拉起；同步页面/API 并重启串流。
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
