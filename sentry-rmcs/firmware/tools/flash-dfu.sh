#!/usr/bin/env bash
# =============================================================================
#  用 dfu-util 把一个 .dfu 烧到 RMCS C 板
#
#  用法： ./flash-dfu.sh <firmware.dfu>
#
#  前提： C 板已经烧好 librmcs bootloader（见 docs/FLASH_C_BOARD.md）
#        板子以 DFU 模式枚举： lsusb 能看到 a11c:d401
# =============================================================================
set -euo pipefail

DFU="${1:-}"
if [[ -z "$DFU" || ! -f "$DFU" ]]; then
    echo "用法: $0 <firmware.dfu>" >&2
    exit 1
fi

if ! command -v dfu-util >/dev/null 2>&1; then
    echo "缺少 dfu-util，请先安装：" >&2
    echo "  Ubuntu/Debian: sudo apt install dfu-util" >&2
    echo "  macOS:         brew install dfu-util" >&2
    exit 1
fi

VIDPID="a11c:d401"
APP_ADDR="0x08010000"

echo "==> 查找 DFU 设备 ${VIDPID}"
if ! dfu-util -d "$VIDPID" -l 2>/dev/null | grep -q "$VIDPID"; then
    echo "找不到 DFU 设备。检查：" >&2
    echo "  1) C 板是否进入 DFU（上电时 bootloader 会主动进 DFU）" >&2
    echo "  2) lsusb 是否能看到 a11c:d401" >&2
    echo "  3) 权限不足时用 sudo 重跑本脚本" >&2
    exit 1
fi

echo "==> 烧写 $(basename "$DFU") -> ${APP_ADDR}"
dfu-util -d "$VIDPID" -a 0 -s "${APP_ADDR}:leave" -D "$DFU"

echo
echo "==> 完成。板子应该已经重启进应用固件。"
echo "    验证： lsusb -d a11c: -v | grep -E 'idProduct|iProduct'"