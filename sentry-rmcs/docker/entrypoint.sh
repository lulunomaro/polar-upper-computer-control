#!/usr/bin/env bash
# =============================================================================
#  sentry-rmcs 容器入口脚本
#  负责：加载 ROS2 环境 + 我们编译好的工作区，然后执行 CMD
# =============================================================================
set -e

# ROS2 基础环境
if [ -f "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash" ]; then
    # shellcheck disable=SC1090
    source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
fi

# 我们自己的工作区
if [ -f /opt/sentry_ws/install/setup.bash ]; then
    # shellcheck disable=SC1091
    source /opt/sentry_ws/install/setup.bash
fi

# 允许通过环境变量覆盖 ROS 域，避免和 NUC 上原有 ROS 环境串台
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"

# 打印 USB 上的 RMCS C 板（排查接线问题用）
if command -v lsusb >/dev/null 2>&1; then
    if lsusb -d a11c: >/dev/null 2>&1; then
        echo "[sentry-rmcs] RMCS C Board detected:"
        lsusb -d a11c:
    else
        echo "[sentry-rmcs] WARNING: no RMCS C Board (VID a11c) found on USB"
        echo "              检查：1) C 板是否上电  2) 是否 --device/-v /dev:/dev 挂进来  3) 是否 --privileged"
    fi
fi

exec "$@"