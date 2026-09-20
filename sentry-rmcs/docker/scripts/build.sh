#!/usr/bin/env bash
# =============================================================================
#  在【开发机】上运行：构建镜像
#
#  用法：
#    ./scripts/build.sh                    # 本机架构
#    ./scripts/build.sh --arm64            # 交叉构建 arm64（NUC 是 ARM 时）
#    ./scripts/build.sh --push             # 构建并推送
# =============================================================================
set -euo pipefail

cd "$(dirname "$0")/.."

IMAGE="${SENTRY_IMAGE:-polarbear/sentry-rmcs:3.3.0b1}"
ROS_DISTRO="${ROS_DISTRO:-jazzy}"
PLATFORM=""
PUSH=0

for arg in "$@"; do
    case "$arg" in
        --arm64)  PLATFORM="linux/arm64"; IMAGE="${IMAGE%-*}-arm64" ;;
        --amd64)  PLATFORM="linux/amd64" ;;
        --push)   PUSH=1 ;;
        *) echo "未知参数: $arg" >&2; exit 1 ;;
    esac
done

if [[ -n "$PLATFORM" ]]; then
    echo "==> buildx build ${PLATFORM} -> ${IMAGE}"
    if [[ $PUSH -eq 1 ]]; then
        docker buildx build --platform "$PLATFORM" \
            --build-arg "ROS_DISTRO=${ROS_DISTRO}" \
            -t "$IMAGE" --push ..
    else
        docker buildx build --platform "$PLATFORM" \
            --build-arg "ROS_DISTRO=${ROS_DISTRO}" \
            -t "$IMAGE" --load ..
    fi
else
    echo "==> build -> ${IMAGE}"
    docker build \
        --build-arg "ROS_DISTRO=${ROS_DISTRO}" \
        -t "$IMAGE" ..
fi

echo
echo "构建完成：${IMAGE}"
docker image ls "$IMAGE"