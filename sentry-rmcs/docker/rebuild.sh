#!/bin/bash
# =============================================================================
#  rebuild.sh —— 在 NUC 上重新编译 ROS2 工作区
#
#  ★ 改 NUC 侧 ROS2 代码时**不需要重建镜像、不需要传镜像**。
#     运行时镜像里本来就有 g++ / cmake / colcon / librmcs，
#     直接拿它当编译器用即可。
#
#  用法（在 NUC 上，本脚本所在目录）：
#      ./rebuild.sh              只编译，不启动容器（安全默认，约 35 秒）
#      ./rebuild.sh --clean      先清增量缓存再全量编译
#      ./rebuild.sh --start      编译成功后显式启动容器（确认安全门后再用）
#
#  目录约定（本脚本假定）：
#      <DEPLOY>/
#        ├── src/          ROS2 源码
#        ├── ws_install/   colcon 产物（docker-compose 把它挂到 /opt/sentry_ws/install）
#        ├── docker/       docker-compose.yml
#        └── rebuild.sh    本脚本
#
#  ⚠️ 刷 C 板固件跟本脚本无关，那个走 dfu-util。
# =============================================================================
set -euo pipefail

DEPLOY="$(cd "$(dirname "$0")" && pwd)"
IMG="${SENTRY_IMAGE:-polarbear/sentry-rmcs:3.3.0b1}"

if [ ! -d "$DEPLOY/src" ]; then
    echo "错误：找不到 $DEPLOY/src"
    echo "请把 ros2_ws/src 的内容放到 $DEPLOY/src 下"
    exit 1
fi

mkdir -p "$DEPLOY/ws_install"

CLEAN=0
AUTO_START=0
for arg in "$@"; do
    case "$arg" in
        --clean) CLEAN=1 ;;
        --start) AUTO_START=1 ;;
        *) echo "未知参数: $arg" >&2; exit 2 ;;
    esac
done

if [ "$CLEAN" = 1 ]; then
    echo ">> 清掉增量缓存"
    docker volume rm -f sentry_build_cache sentry_log_cache >/dev/null 2>&1 || true
fi

echo ">> 编译（源码 $DEPLOY/src）"
docker run --rm \
    -v "$DEPLOY/src:/ws/src:ro" \
    -v "$DEPLOY/ws_install:/ws/install" \
    -v "sentry_build_cache:/ws/build" \
    -v "sentry_log_cache:/ws/log" \
    --entrypoint bash "$IMG" -lc '
        set -e
        source /opt/ros/jazzy/setup.bash
        export CMAKE_PREFIX_PATH=/opt/librmcs:${CMAKE_PREFIX_PATH}
        cd /ws
        colcon build --merge-install \
            --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
    '

echo ">> 产物检查："
ls "$DEPLOY/ws_install/lib/sentry_control/" 2>/dev/null | sed 's/^/     /' || echo "     (空 —— 编译可能失败)"

if [ -f "$DEPLOY/docker/docker-compose.yml" ] && [ "$AUTO_START" = 1 ]; then
    echo ">> --start 已指定：显式启动容器"
    ( cd "$DEPLOY/docker" && docker compose up -d --force-recreate )
elif [ -f "$DEPLOY/docker/docker-compose.yml" ]; then
    echo ">> 安全默认：本次只编译，不自动启动容器"
    echo "   要启动请确认 enable_output=false，并显式执行："
    echo "   cd $DEPLOY/docker && docker compose up -d"
fi
echo ">> 完成"