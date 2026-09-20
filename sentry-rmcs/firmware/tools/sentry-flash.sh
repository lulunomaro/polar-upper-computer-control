#!/usr/bin/env bash
# =============================================================================
#  sentry-flash —— RMCS C 板固件烧录（容器内使用）
#
#  特性：
#    - 自动识别板子是「app 模式」还是「DFU 模式」
#    - app 模式下用 dfu-util -e 发 DFU_DETACH，板子自己软重启进 bootloader
#      （librmcs c_board app 开了 CFG_TUD_DFU_RUNTIME，所以**不用按任何按键**）
#    - 不传参数时烧镜像里自带的固件
#    - 烧完自动校验
#
#  用法：
#    sentry-flash                       # 烧镜像自带的固件
#    sentry-flash /path/to/other.dfu    # 烧指定的 dfu
#    sentry-flash --list                # 只看设备状态，不动手
#    sentry-flash --yes                 # 不询问直接烧
#
#  背景知识：
#    app 模式的 USB 描述符：CFG_TUD_DFU_RUNTIME=1, CFG_TUD_DFU=0
#    bootloader 模式：      CFG_TUD_DFU=1
#    两边的 VID:PID 都是 a11c:d401
#    应用区地址：0x08010000（bootloader 占 0x08000000..0x08010000）
# =============================================================================
set -euo pipefail

VIDPID="a11c:d401"
APP_ADDR="0x08010000"
DEFAULT_FW="/opt/sentry/firmware/librmcs-firmware-c_board-3.3.0-beta.1-debug.dfu"

LIST_ONLY=0
ASSUME_YES=0
FW=""

while [[ $# -gt 0 ]]; do
    case "$1" in
        -l|--list)  LIST_ONLY=1; shift ;;
        -y|--yes)   ASSUME_YES=1; shift ;;
        -h|--help)  sed -n '2,30p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
        -*)         echo "未知参数: $1" >&2; exit 1 ;;
        *)          FW="$1"; shift ;;
    esac
done

[[ -z "$FW" ]] && FW="$DEFAULT_FW"

# ---------------------------------------------------------------------------
say()  { printf '\033[1;36m==>\033[0m %s\n' "$*"; }
warn() { printf '\033[1;33m[!]\033[0m %s\n' "$*" >&2; }
die()  { printf '\033[1;31m[✗]\033[0m %s\n' "$*" >&2; exit 1; }

# ---------------------------------------------------------------------------
#  0. 前置检查
# ---------------------------------------------------------------------------
command -v dfu-util >/dev/null 2>&1 || die "没有 dfu-util。镜像里应该自带，检查一下。"

if [[ "$LIST_ONLY" -eq 0 ]]; then
    [[ -f "$FW" ]] || die "找不到固件文件：$FW"
fi

# ---------------------------------------------------------------------------
#  1. 找设备 + 判断模式
# ---------------------------------------------------------------------------
# dfu-util -l 的输出里：
#   找到运行时接口  -> "Found Runtime: [a11c:d401] ... DFU Runtime"
#   找到 DFU 下载接口 -> "Found DFU: [a11c:d401] ..."
probe() {
    dfu-util -d "$VIDPID" -l 2>&1 || true
}

MODE="none"
OUT="$(probe)"
if grep -q "Found DFU:" <<<"$OUT"; then
    MODE="dfu"
elif grep -q "Found Runtime:" <<<"$OUT"; then
    MODE="runtime"
elif grep -q "$VIDPID" <<<"$OUT"; then
    MODE="unknown"
fi

if [[ "$LIST_ONLY" -eq 1 ]]; then
    say "设备探测（$VIDPID）"
    echo "$OUT" | sed 's/^/    /'
    echo
    case "$MODE" in
        dfu)     say "状态：已处于 DFU 模式，可以直接烧" ;;
        runtime) say "状态：app 模式（有 DFU Runtime），烧录时会自动切到 DFU" ;;
        unknown) warn "状态：看到了设备但没识别出 DFU 接口" ;;
        none)    warn "状态：没找到板子。检查 USB 连接、容器是否 --privileged、-v /dev:/dev" ;;
    esac
    exit 0
fi

case "$MODE" in
    none) die "没找到 RMCS C 板（$VIDPID）。
  排查：
    1) C 板是否上电、USB 是否插好
    2) 容器是否 --privileged 并且 -v /dev:/dev
    3) 宿主机上 lsusb -d a11c: 能不能看到" ;;
    unknown) warn "设备在，但 DFU 接口没识别出来，仍然尝试烧录..." ;;
esac

# ---------------------------------------------------------------------------
#  2. 确认
# ---------------------------------------------------------------------------
say "固件：$(basename "$FW")  ($(stat -c%s "$FW") 字节)"
say "当前模式：$MODE"

if [[ "$ASSUME_YES" -eq 0 ]]; then
    echo
    warn "即将烧写 C 板。DFU_DETACH 会让板子复位、上位机断连，此时电机只剩电调 CAN 超时兜底。"
    warn "烧录前务必把车架起来（轮子离地）。"
    read -r -p "继续？[y/N] " ans
    [[ "$ans" == "y" || "$ans" == "Y" ]] || { echo "已取消"; exit 0; }
fi

# ---------------------------------------------------------------------------
#  3. app 模式 -> 让它自己进 DFU
# ---------------------------------------------------------------------------
if [[ "$MODE" == "runtime" || "$MODE" == "unknown" ]]; then
    say "发送 DFU_DETACH，让板子重启进 bootloader..."
    # -e 是 detach；设备会复位并重新枚举
    dfu-util -d "$VIDPID" -e >/dev/null 2>&1 || warn "detach 返回非 0，继续尝试"

    say "等待重新枚举"
    for i in $(seq 1 40); do
        sleep 0.25
        OUT="$(probe)"
        if grep -q "Found DFU:" <<<"$OUT"; then
            say "已进入 DFU 模式（等待 $((i*250))ms）"
            MODE="dfu"
            break
        fi
    done

    if [[ "$MODE" != "dfu" ]]; then
        warn "没能自动进入 DFU"
        echo "  最后一次探测输出："
        echo "$OUT" | sed 's/^/    /'
        die "请检查：板子上是否真的烧了 librmcs bootloader（见 docs/FLASH_C_BOARD.md）"
    fi
fi

# ---------------------------------------------------------------------------
#  4. 烧写
# ---------------------------------------------------------------------------
say "烧写到 $APP_ADDR ..."
if ! dfu-util -d "$VIDPID" -a 0 -s "${APP_ADDR}:leave" -D "$FW"; then
    die "烧写失败（见上面的 dfu-util 输出）"
fi

# ---------------------------------------------------------------------------
#  5. 校验
# ---------------------------------------------------------------------------
say "等待应用固件重新枚举"
sleep 2
OUT="$(probe)"
if grep -q "Found Runtime:" <<<"$OUT"; then
    say "✅ 烧录成功 —— 板子已回到 app 模式"
    echo
    echo "    下一步：确认上位机能连上"
    echo "      ros2 topic echo /sentry/board_status"
    exit 0
elif grep -q "Found DFU:" <<<"$OUT"; then
    warn "板子还停在 DFU 模式。可能固件启动失败。"
    echo "$OUT" | sed 's/^/    /'
    exit 2
else
    warn "烧完看不到设备了。检查 USB 线，或重插一次。"
    exit 2
fi