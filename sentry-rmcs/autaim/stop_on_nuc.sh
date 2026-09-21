#!/usr/bin/env bash
set -uo pipefail
docker rm -f rmcs-autaim >/dev/null 2>&1 || true
docker exec sentry-rmcs pkill -f autoaim_bridge >/dev/null 2>&1 || true
cd "$HOME/sentry-rmcs-deploy" && bash sentry-safe-off.sh
