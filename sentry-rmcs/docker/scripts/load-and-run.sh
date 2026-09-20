#!/usr/bin/env bash
# =============================================================================
#  在【NUC】上运行：加载镜像并启动，不干扰 NUC 上原有环境
#
#  用法：
#    ./load-and-run.sh sentry-rmcs-3.3.0b1-amd64.tar.gz
#
#  做的事：
#    1. gunzip | docker load
#    2. 校验 docker compose 可用
#    3. docker compose up -d （project 名固定为 sentryrmcs）
#
#  不会做的事（保证不干扰原环境）：
#    - 不 apt install 任何东西
#    - 不修改 /etc/udev、/etc/docker/daemon.json
#    - 不停止/删除任何已有容器
#    - 不覆盖 ~/.bashrc
# =============================================================================
set -euo pipefail

ARCHIVE="${1:-}"
if [[ -z "$ARCHIVE" ]]; then
    echo "用法: $0 <sentry-rmcs-*.tar.gz>" >&2
    exit 1
fi
if [[ ! -f "$ARCHIVE" ]]; then
    echo "找不到文件: $ARCHIVE" >&2
    exit 1
fi

cd "$(dirname "$0")/.."

# --- 0. 环境自检 -------------------------------------------------------------
if ! command -v docker >/dev/null 2>&1; then
    echo "错误：这台机器上没有 docker" >&2
    exit 1
fi
if ! docker info >/dev/null 2>&1; then
    echo "错误：docker daemon 没在跑，或者当前用户没有权限" >&2
    echo "      试试： sudo systemctl start docker  或  sudo usermod -aG docker $USER" >&2
    exit 1
fi

# compose v2 (docker compose) 或 v1 (docker-compose)
if docker compose version >/dev/null 2>&1; then
    COMPOSE="docker compose"
elif command -v docker-compose >/dev/null 2>&1; then
    COMPOSE="docker-compose"
else
    echo "错误：找不到 docker compose（v2 或 v1 都没有）" >&2
    exit 1
fi
echo "==> 使用 compose: ${COMPOSE}"

# --- 1. 检查 ROS 域冲突 ------------------------------------------------------
DOMAIN="$(grep -E '^ROS_DOMAIN_ID=' .env 2>/dev/null | cut -d= -f2 || echo 42)"
if docker ps --format '{{.Names}}' 2>/dev/null | grep -qv '^sentry-rmcs$'; then
    echo "提示：检测到 NUC 上已有其它容器。本环境使用 ROS_DOMAIN_ID=${DOMAIN}、"
    echo "      compose project 'sentryrmcs'，不会影响它们。"
fi

# --- 2. 加载镜像 -------------------------------------------------------------
echo "==> 加载镜像（可能需要 1-3 分钟）"
gunzip -c "$ARCHIVE" | docker load

# --- 3. 编译 ROS2 工作区 -----------------------------------------------------
#   ⚠️ docker-compose.yml 把 ../ws_install 挂到容器里的 /opt/sentry_ws/install。
#      如果它是空的，容器里就找不到任何节点。这里自动补一次编译。
DEPLOY_ROOT="$(cd .. && pwd)"
if [ ! -x "${DEPLOY_ROOT}/ws_install/lib/sentry_control/gimbal_controller_node" ]; then
    if [ -x "${DEPLOY_ROOT}/rebuild.sh" ]; then
        echo "==> ws_install 还没有产物，先在 NUC 上编译（约 35 秒，不用重建镜像）"
        ( cd "$DEPLOY_ROOT" && ./rebuild.sh )
    else
        echo "警告：${DEPLOY_ROOT}/ws_install 是空的，也找不到 rebuild.sh" >&2
        echo "      容器起来后会报 package not found。请先把 rebuild.sh 和 src/ 放好。" >&2
    fi
else
    echo "==> ws_install 已有产物，跳过编译（要重编就手动跑 ${DEPLOY_ROOT}/rebuild.sh）"
fi

# --- 4. 启动 -----------------------------------------------------------------
echo "==> 启动服务"
${COMPOSE} up -d

echo
echo "==> 状态"
${COMPOSE} ps

echo
echo "完成。常用命令："
echo "  看实时日志:   ${COMPOSE} logs -f sentry"
echo "  进容器:       ${COMPOSE} exec sentry bash"
echo "  重启:         ${COMPOSE} restart sentry"
echo "  停止(保留镜像): ${COMPOSE} down"
echo
echo "进容器后可以验证设备："
echo "  lsusb -d a11c:          # 应该看到 RMCS C Board"
echo "  ros2 topic list         # 应该看到 /sentry/... 话题"