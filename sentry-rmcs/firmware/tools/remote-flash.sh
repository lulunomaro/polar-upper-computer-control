#!/usr/bin/env bash
# =============================================================================
#  remote-flash —— 从开发机 SSH 到 NUC，远程烧录 C 板固件
#
#  场景：C 板插在 NUC 上，人在开发机（或任何能 ssh 到 NUC 的地方）。
#        不需要碰 NUC，也不需要碰 C 板。
#
#  原理：
#    开发机 --ssh--> NUC --docker exec--> 容器里的 dfu-util --USB--> C 板
#
#  参数可以写在环境变量里，避免每次敲：
#    export SENTRY_NUC=ubuntu@192.168.1.100
#    export SENTRY_CONTAINER=sentry-rmcs
#
#  用法：
#    ./remote-flash.sh                                  # 烧镜像自带固件
#    ./remote-flash.sh --list                           # 看板子状态
#    ./remote-flash.sh --fw /path/to/other.dfu          # 烧指定固件
#    ./remote-flash.sh --yes                            # 不询问
#    ./remote-flash.sh --host user@nuc --container name
# =============================================================================
set -euo pipefail

HOST="${SENTRY_NUC:-}"
CONTAINER="${SENTRY_CONTAINER:-sentry-rmcs}"
FW=""
LIST_ONLY=0
ASSUME_YES=0
COMPOSE_DIR="${SENTRY_COMPOSE_DIR:-~/sentry-rmcs-docker}"

while [[ $# -gt 0 ]]; do
    case "$1" in
        --host)      HOST="$2"; shift 2 ;;
        --container) CONTAINER="$2"; shift 2 ;;
        --fw)        FW="$2"; shift 2 ;;
        --compose-dir) COMPOSE_DIR="$2"; shift 2 ;;
        --list)      LIST_ONLY=1; shift ;;
        --yes)       ASSUME_YES=1; shift ;;
        -h|--help)   sed -n '2,26p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
        *) echo "未知参数: $1" >&2; exit 1 ;;
    esac
done

say()  { printf '\033[1;36m==>\033[0m %s\n' "$*"; }
warn() { printf '\033[1;33m[!]\033[0m %s\n' "$*" >&2; }
die()  { printf '\033[1;31m[✗]\033[0m %s\n' "$*" >&2; exit 1; }

# ---------------------------------------------------------------------------
[[ -z "$HOST" ]] && die "没有指定 NUC。用 --host user@ip，或者设置环境变量 SENTRY_NUC"

command -v ssh >/dev/null || die "本机没有 ssh 客户端"

say "NUC = $HOST"
say "容器 = $CONTAINER"

# ---------------------------------------------------------------------------
#  1. 连通性 + 容器状态
# ---------------------------------------------------------------------------
ssh -o ConnectTimeout=8 -o BatchMode=yes "$HOST" true 2>/dev/null \
    || die "ssh 连不上 $HOST。
  排查：
    1) IP / 用户名对不对
    2) 免密配了吗（ssh-copy-id $HOST）
    3) NUC 的 sshd 开了吗（sudo systemctl start ssh）"

RUNNING="$(ssh "$HOST" "docker inspect -f '{{.State.Running}}' $CONTAINER 2>/dev/null || echo missing")"
if [[ "$RUNNING" != "true" ]]; then
    die "容器 $CONTAINER 不在运行（状态：$RUNNING）。
  在 NUC 上启动：
    cd $COMPOSE_DIR && docker compose up -d"
fi
say "容器在运行 ✓"

# ---------------------------------------------------------------------------
#  2. 如果需要，把固件拷到 NUC
# ---------------------------------------------------------------------------
IN_CONTAINER_FW=""
if [[ -n "$FW" ]]; then
    [[ -f "$FW" ]] || die "本机找不到固件：$FW"
    REMOTE_TMP="/tmp/$(basename "$FW")"
    say "上传固件：$(basename "$FW") -> $HOST:$REMOTE_TMP"
    scp -q "$FW" "$HOST:$REMOTE_TMP"
    # 再从 NUC 弄进容器
    ssh "$HOST" "docker cp $REMOTE_TMP $CONTAINER:/tmp/$(basename "$FW")"
    ssh "$HOST" "rm -f $REMOTE_TMP"
    IN_CONTAINER_FW="/tmp/$(basename "$FW")"
    say "固件已放进容器 ✓"
else
    say "使用容器自带的固件"
fi

# ---------------------------------------------------------------------------
#  3. 组装容器内命令
# ---------------------------------------------------------------------------
FLASH_ARGS=()
[[ "$LIST_ONLY" -eq 1 ]] && FLASH_ARGS+=("--list")
[[ "$ASSUME_YES" -eq 1 ]] && FLASH_ARGS+=("--yes")
[[ -n "$IN_CONTAINER_FW" ]] && FLASH_ARGS+=("$IN_CONTAINER_FW")

# 加 -t 是因为 sentry-flash 在非 --yes 时会 read 询问
SSH_TTY=""
[[ "$ASSUME_YES" -eq 0 && "$LIST_ONLY" -eq 0 ]] && SSH_TTY="-t"

# shellcheck disable=SC2086
ssh $SSH_TTY "$HOST" \
    "docker exec -i $CONTAINER /opt/sentry/sentry-flash.sh ${FLASH_ARGS[*]:-}"

RC=$?
if [[ $RC -eq 0 ]]; then
    say "远程烧录完成 ✅"
else
    warn "远程烧录返回 $RC"
fi
exit $RC