# C 板烧录指南（哨兵）

把哨兵 C 板从 **StandardRobotpp 固件** 换成 **librmcs c_board 固件**。

---

## 0. 先搞清楚会失去什么 ⚠️

烧完之后，C 板**不再有任何控制逻辑**：

| 功能 | 烧之前 | 烧之后 |
|---|---|---|
| 底盘 PID | C 板 | **没了**（必须 NUC 跑） |
| 云台 PID / 自稳 | C 板 | **没了** |
| 射击 / 防堵转 | C 板 | **没了** |
| 姿态解算 | C 板 | **没了**（BMI088 原始数据直传 NUC） |
| 遥控器解析 | C 板 | **没了**（DBUS 原始帧直传 NUC） |
| 裁判系统解析 | C 板 | **没了**（串口直通 NUC） |
| 选手端 UI | C 板 | **没了**（要在 NUC 上重画） |
| CAN / UART 收发 | C 板 | ✅ 保留（这就是它唯一的工作） |

**所以：NUC 侧没跑起来之前，车是不会动的。** 不要在没有 NUC 的情况下烧。

---

## 1. 备份原固件（必做）

烧之前把现在能用的 StandardRobotpp 固件留一份，回退时用。

### 方法 A：从 Keil 工程重新构建（推荐）
```bash
# 在 Windows 上，用 Keil MDK 打开
#   StandardRobotpp/MDK-ARM/standard_robot.uvprojx
# 直接 Build，产物在 MDK-ARM/standard_tpye_c/standard_robot.hex
# 把这个文件编号存档，例如 sentry_standardrobotpp_2026xxxx.hex
```

### 方法 B：从板子上读回来（Keil + ST-Link）
Keil 里 `Flash -> Configure Flash Tools -> Debug -> ST-Link`，
用 ST-Link Utility 或 STM32CubeProgrammer 把整片 Flash 读出来存成 `.hex`。

---

## 2. 需要的东西

| 物品 | 说明 |
|---|---|
| ST-Link V2 / V3 | 第一次必须用 SWD，因为板子上还没有 bootloader |
| STM32CubeProgrammer | ST 官方烧录工具（也可以用 Keil） |
| `firmware/c_board/librmcs-bootloader-c_board-debug.elf` | bootloader，烧到 `0x08000000` |
| `firmware/c_board/librmcs-firmware-c_board-3.3.0-beta.1-debug.dfu` | 应用固件，通过 USB DFU 烧 |

## 3. Flash 分区布局（librmcs 的约定）

| 区域 | 地址范围 | 内容 |
|---|---|---|
| Bootloader | `0x08000000` – `0x08010000` (64 KB) | 不常变，只在首次烧 |
| Application | `0x08010000` – `0x08100000` (960 KB) | 主固件，之后走 USB DFU 升级 |

---

## 4. 第一次烧：用 ST-Link 烧 bootloader

1. C 板断电，接上 ST-Link：
   ```
   ST-Link SWD  ->  C 板
   SWCLK        ->  SWCLK
   SWDIO        ->  SWDIO
   GND          ->  GND
   3V3          ->  3V3
   ```
2. 打开 STM32CubeProgrammer，选 `ST-LINK`，连接。
3. 打开 `librmcs-bootloader-c_board-debug.elf`，起始地址确认是 `0x08000000`。
4. **Full chip erase** 后烧写。
5. 断开 ST-Link，重新上电。

上电后板子应该以 DFU 模式枚举（USB VID:PID = `a11c:d401`，DFU 类设备）。

验证：
```bash
# Linux
lsusb -d a11c:
# 应该看到 a11c:d401
```

---

## 5. 烧应用固件：用 USB DFU

### Linux / NUC / WSL（推荐）
```bash
sudo apt install dfu-util          # 只在需要的那台机器上装，NUC 上容器里已有
../../firmware/tools/flash-dfu.sh ../../firmware/c_board/librmcs-firmware-c_board-3.3.0-beta.1-debug.dfu
```

或者手工：
```bash
dfu-util -d a11c:d401 -a 0 -s 0x08010000:leave -D librmcs-firmware-c_board-3.3.0-beta.1-debug.dfu
```

### Windows
用 STM32CubeProgrammer 的 USB 模式，或 `dfu-util.exe`：
```powershell
.\firmware\tools\flash-dfu.ps1 -Dfu .\firmware\c_board\librmcs-firmware-c_board-3.3.0-beta.1-debug.dfu
```

---

## 6. 验证烧成功

```bash
lsusb -d a11c: -v 2>/dev/null | grep -E 'idVendor|idProduct|iProduct'
# 期望：a11c:d401，产品名里带 RMCS
```

在容器里：
```bash
docker compose exec sentry ros2 topic echo /sentry/board_status
# connected: true, rx_rate_hz > 0 就说明通了
```

---

## 7. 以后升级固件

bootloader 存在之后，升级只需要 DFU，不用再拆车接 ST-Link：

```bash
# 新版本 dfu 从 librmcs release 下载
../../firmware/tools/flash-dfu.sh <新的>.dfu
```

---

## 8. 回退到 StandardRobotpp

板子断电，接 ST-Link，用 STM32CubeProgrammer：

1. **Full chip erase**（把 bootloader 也擦掉）
2. 烧回第 1 步备份的 `sentry_standardrobotpp_*.hex`，起始地址 `0x08000000`
3. 断电重上电

这样就完全回到原来的状态了。

---

## 9. 常见问题

| 现象 | 原因 | 处理 |
|---|---|---|
| `lsusb` 看不到 `a11c:` | 只烧了 app 没烧 bootloader，或者 app 启动失败 | 检查 bootloader 是否在 `0x08000000`；重新烧 |
| 看到 `a11c:d401` 但 NUC 连不上 | 不是 c_board 固件，或者容器没有 `--privileged` | 确认 product string；检查 compose 的 `privileged` 和 `/dev` 挂载 |
| DFU 烧写报 `LIBUSB_ERROR_ACCESS` | 权限不够 | 用 `sudo`，或走容器 `--privileged` |
| 烧完车不动 | **正常**，控制逻辑已经搬到 NUC 了 | 启动 NUC 上的 `sentry_bridge` 和控制节点 |
| 想同时保留两套固件 | — | 不可能。librmcs 和 StandardRobotpp 是互斥的两套架构 |

---

## 10. 固件版本记录

| 文件 | 版本 | 来源 |
|---|---|---|
| `librmcs-bootloader-c_board-debug.elf` | v3.3.0-beta.1 | https://github.com/Alliance-Algorithm/librmcs/releases/tag/v3.3.0b1 |
| `librmcs-firmware-c_board-3.3.0-beta.1-debug.dfu` | v3.3.0-beta.1 | 同上 |

### 为什么用 beta 而不是 stable 的 v3.2.0

librmcs `v3.2.0` 用的是**旧 API**（`librmcs/agent/c_board.hpp`，且没有 CAN/UART 的
spec 描述符），而 `v3.3.0b1` 起改成了 `librmcs/board/c_board.hpp` + `spec/c_board/{can,uart}.hpp`。

上位机侧的 `sentry_bridge` 是按新 API 写的，所以**固件和 SDK 都必须用 v3.3.0b1**，
版本不匹配会连不上。两者要成对升级。

## 11. 新 C 板烧录记录（2026-09-30）

- STM32F407，Flash 1 MiB；芯片 UID：`003d0056 59485006 20363739`。
- 烧录前 USB：`0483:5740`，虚拟串口序列号 `2073378F5948`。
- 使用 Windows 本机 ST-Link V2，通过 SWD 完整备份原 Flash 后烧入本仓库
  `firmware/c_board/` 的 v3.3.0-beta.1 bootloader 和应用，两者均经过 OpenOCD 校验。
- 应用还通过 NUC 容器内的 DFU 下载流程写入一次，完成 bootloader 的应用元数据；
  只用 SWD 写应用二进制后，本次观察到板子仍停在 DFU 模式。
  此 bootloader 使用标准 DFU 接口，应用地址由 bootloader 决定：

  ```bash
  docker cp ~/sentry-rmcs-deploy/firmware/librmcs-firmware-c_board-3.3.0-beta.1-debug.dfu sentry-rmcs:/tmp/rmcs_cboard.dfu
  docker exec sentry-rmcs dfu-util -d a11c:d401 -a 0 -D /tmp/rmcs_cboard.dfu
  ```

- 烧录后 USB：`a11c:d401`，`RMCS Agent v3.3.0-beta.1`；RMCS 序列号：
  `D4-484B-453B-39C3-DDB8-D4F9-A11E`。
- 重启桥接容器后，`/sentry/imu` 有有效加速度、角速度、温度和板端时间戳，
  发布频率约 250 Hz。此话题类型是 `sentry_msgs/msg/ImuSample`。
- 当前无 CAN 回包；`board_status.connected` 根据 CAN 回包更新，所以此时为 false，
  不能仅用它判断这块未接入电机反馈的新板是否完成烧录。CAN/遥控器尚未验收。
- 控制容器恢复为 `enabled:=bridge,imu,gimbal`，`enable_output=false`；未启动拨弹控制节点。

原 Flash 备份保存在本地 `build_artifacts/cboard_flash_20260930_2073378F5948/`
（不纳入 Git），文件为 `original_flash_08000000_1MiB.bin`。

| 内容 | SHA256 |
|---|---|
| 原 Flash 备份 | `a87f309c49a0d8ff18bf7e53aae69aeac2648d4fa66736c3b08b76a8c3ea7dc5` |
| 应用有效载荷（118544 字节） | `b17189d28d751cb21e86b1eb788368d8360423ace8ec81d37954b0e9a0c2031f` |
| 仓库 DFU 文件 | `0c2d8b7b97450eaf7585a7c688e6f6327a425755586de860d14d9a65c955987c` |
