#!/usr/bin/env bash
# 在 NUC 上一键启动 RMCS 自瞄联调：我们的哨兵栈(云台+IMU) + 桥 + RMCS 自瞄容器(相机)
# 用法: bash autaim/run_on_nuc.sh ["--yaw-offset -1.2 .."]
set -euo pipefail
DEPLOY="$HOME/sentry-rmcs-deploy"
DOMAIN="${ROS_DOMAIN_ID:-42}"
BRIDGE_ARGS="${1:-}"

echo ">> 1) 启动哨兵栈（bridge,imu,gimbal）"
cd "$DEPLOY/docker"
sed -i "s/^SENTRY_ENABLED=.*/SENTRY_ENABLED=bridge,imu,gimbal/" .env
docker compose up -d --force-recreate

echo ">> 2) 启动自瞄桥（我们的 IMU <-> /sentry/command）"
docker exec -d sentry-rmcs bash -lc "source /opt/sentry_ws/install/setup.bash && python3 -m sentry_tuner.autoaim_bridge $BRIDGE_ARGS > /tmp/autoaim_bridge.log 2>&1"

echo ">> 3) 启动 RMCS 自瞄容器（相机 + 自瞄 + 适配组件）"
docker rm -f rmcs-autaim >/dev/null 2>&1 || true
docker run -d --name rmcs-autaim --privileged -v /dev:/dev --network host \
  -e ROS_DOMAIN_ID="$DOMAIN" -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
  -v "$HOME/sentry-rmcs-deploy/autaim/sentry_autoaim_cam.yaml:/cfg.yaml:ro" \
  polarbear/rmcs-autaim:1.0 \
  bash -lc "source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash && ros2 run rmcs_executor rmcs_executor --ros-args --params-file /cfg.yaml"

echo ">> 已启动。日志:"
echo "   docker logs -f rmcs-autaim        # 自瞄本体"
echo "   docker exec sentry-rmcs tail -f /tmp/autoaim_bridge.log   # 桥"
echo "   docker exec sentry-rmcs ros2 topic echo /sentry/autoaim_out --once   # 自瞄输出"
