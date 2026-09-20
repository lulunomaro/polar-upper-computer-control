#!/usr/bin/env bash
# =============================================================================
#  sentry-safe-off.sh —— NUC 上电后的第一道物理安全闸
#
#  作用：
#    1. 停掉 sentry 容器；
#    2. 清掉容器的 restart=unless-stopped，NUC 重启也不会自动拉起；
#    3. 把 .env 强制写成只启 bridge,imu,referee（没有控制节点）；
#    4. 把 compose 的默认 restart 策略写回 no。
#
#  在 NUC 单独通电、但机器人电机总线还没上电时，先执行本脚本。
# =============================================================================
set -euo pipefail
ROOT="$(cd "$(dirname "$0")" && pwd)"
cd "$ROOT/docker"

echo ">> 停止 sentry 容器（保留镜像和数据）"
docker compose down --remove-orphans 2>/dev/null || true
docker stop sentry-rmcs 2>/dev/null || true
docker update --restart=no sentry-rmcs 2>/dev/null || true

echo ">> 写回安全节点集合"
if grep -q '^SENTRY_ENABLED=' .env 2>/dev/null; then
    sed -i 's/^SENTRY_ENABLED=.*/SENTRY_ENABLED=bridge,imu,referee/' .env
else
    printf '
SENTRY_ENABLED=bridge,imu,referee
' >> .env
fi
if grep -q '^SENTRY_RESTART_POLICY=' .env 2>/dev/null; then
    sed -i 's/^SENTRY_RESTART_POLICY=.*/SENTRY_RESTART_POLICY=no/' .env
else
    printf 'SENTRY_RESTART_POLICY=no
' >> .env
fi

echo ">> 确认状态（必须看不到 sentry-rmcs 在运行）"
docker ps --filter name=sentry-rmcs --format 'table {{.Names}}	{{.Status}}'
echo ">> 安全落闸完成：现在没有云台/底盘/射击控制器，bridge 的指令看门狗保持 0 输出。"
