# 01 · C 板烧录

把哨兵 C 板从 **StandardRobotpp 固件** 换成 **librmcs c_board 固件**。

---

## 0. 会失去什么（先看清楚再动手）

烧完之后，C 板**不再有任何控制逻辑**：

| 功能 | 烧之前 | 烧之后 |
|---|---|---|
| 底盘 / 云台 / 射击 PID | C 板 | **没了**，必须 NUC 跑 |
| 姿态解算 | C 板 | **没了**，BMI088 原始数据直传 NUC |
| 遥控器解析 | C 板 | **没了**，DBUS 原始帧直传 NUC |
| 裁判系统解析 | C 板 | **没了**，串口直通 NUC |
| 选手端 UI | C 板 | **没了**，要在 NUC 上重画 |
| CAN / UART 收发 | C 板 | ✅ 保留（这就是它唯一的工作） |

**NUC 侧没跑起来之前，车是不会动的。** 不要在没有 NUC 的情况下烧。

---

## 1. 需要的东西

| 物品 | 说明 |
|---|---|
| ST-Link V2 / V3 | **第一次必须用**，因为板子上还没有 bootloader |
| STM32CubeProgrammer | ST 官方烧录工具（也可以用 Keil） |
| `firmware/librmcs-bootloader-c_board-debug.elf` | bootloader，烧到 `0x08000000` |
| `firmware/librmcs-firmware-c_board-3.3.0-beta.1-debug.dfu` | 应用固件，USB DFU 烧 |

## Flash 分区（librmcs 约定）

| 区域 | 地址范围 | 内容 |
|---|---|---|
| Bootloader | `0x08000000` – `0x08010000` (64 KB) | 只在首次烧 |
| Application | `0x08010000` – `0x08100000` (960 KB) | 主固件，之后走 USB DFU 升级 |

---

## 2. 第一次烧：ST-Link 烧 bootloader

1. C 板断电，接上 ST-Link：

   ```
   ST-Link SWD  →  C 板
   SWCLK        →  SWCLK
   SWDIO        →  SWDIO
   GND          →  GND
   3V3          →  3V3
   ```

2. 打开 STM32CubeProgrammer → 选 `ST-LINK` → 连接
3. 打开 `firmware/librmcs-bootloader-c_board-debug.elf`，起始地址确认 `0x08000000`
4. **Full chip erase** 后烧写
5. 断开 ST-Link，重新上电

上电后板子应该以 DFU 模式枚举（VID:PID = `a11c:d401`）。

---

## 3. 烧应用固件：USB DFU

> 先给脚本加执行权限（Windows 打的 zip 不保留 Unix 执行位）：
> ```bash
> chmod +x tools/*.sh
> ```

### 方式 A：NUC 上的容器里（推荐，也最常用）

```bash
# NUC 上，容器已经在跑
docker exec -it sentry-rmcs sentry-flash --list     # 先看板子状态
docker exec -it sentry-rmcs sentry-flash            # 烧镜像自带固件
```

`--list` 的输出会告诉你板子在哪个模式：

```
Found Runtime: [a11c:d401] ... DFU Runtime     ← app 模式，烧录时会自动切 DFU
Found DFU:     [a11c:d401] ...                 ← 已在 DFU 模式
```

### 方式 B：从开发机 SSH 远程烧（不碰 NUC，不碰板子）

**关键**：librmcs 的 app 开了 `CFG_TUD_DFU_RUNTIME`，
`dfu-util -e` 能让板子**自己软重启进 bootloader**——不需要按键、不需要拔插、不需要 ST-Link。

```bash
export SENTRY_NUC=user@192.168.1.100
export SENTRY_CONTAINER=sentry-rmcs

./tools/remote-flash.sh --list      # 看状态
./tools/remote-flash.sh             # 烧
./tools/remote-flash.sh --fw /path/to/other.dfu   # 烧指定固件
```

Windows PowerShell：

```powershell
$env:SENTRY_NUC = "user@192.168.1.100"
.\tools\remote-flash.ps1 -List
.\tools\remote-flash.ps1
```

### 方式 C：直接在装了 dfu-util 的 Linux 机器上

```bash
./tools/flash-dfu.sh firmware/librmcs-firmware-c_board-3.3.0-beta.1-debug.dfu
```

---

## 4. 验证烧成功

```bash
lsusb -d a11c: -v 2>/dev/null | grep -E 'idProduct|iProduct'
# 期望：a11c:d401，产品名带 RMCS

# 在 NUC 的容器里
docker exec -it sentry-rmcs ros2 topic echo /sentry/board_status
# connected: true, rx_rate_hz > 0 就说明通了
```

---

## 5. 回退到 StandardRobotpp

板子断电，接 ST-Link，用 STM32CubeProgrammer：

1. **Full chip erase**（把 bootloader 也擦掉）
2. 烧回第 0 节备份的 `sentry_standardrobotpp_*.hex`，起始地址 `0x08000000`
3. 断电重上电

---

## 6. 常见问题

| 现象 | 原因 | 处理 |
|---|---|---|
| `lsusb` 看不到 `a11c:` | 只烧了 app 没烧 bootloader，或 app 启动失败 | 检查 bootloader 是否在 `0x08000000` |
| 看到设备但 NUC 连不上 | 不是 c_board 固件，或容器没 `--privileged` | 确认 product string；检查 compose |
| **`没能自动进入 DFU`** | 板上不是 librmcs bootloader | 先按第 2 节用 ST-Link 烧 bootloader |
| DFU 烧写报 `LIBUSB_ERROR_ACCESS` | 权限不够 | 用 `sudo`，或走容器 `--privileged` |
| 烧完车不动 | **正常**，控制逻辑已搬到 NUC | 启动 NUC 上的节点 |
| Windows 容器里烧不了 | Docker Desktop 不透传 USB | 走远程烧录，或到 NUC 上烧 |

### 紧急恢复

如果烧坏了进不去 app，**必须接 ST-Link**：

1. 板子断电，接 ST-Link
2. STM32CubeProgrammer → **Full chip erase**
3. 烧回备份的 `sentry_standardrobotpp_*.hex`（起始 `0x08000000`）

> 所以**第一次烧之前一定要备份原固件**。

---

## 7. ⚠️ 烧录期间的安全

DFU_DETACH 会让板子复位、librmcs 断连。此期间：
- 控制在上位机（NUC）
- 电机只剩电调自身的 CAN 超时兜底（约 1 秒）

**烧录前必须把车架起来（轮子离地）。**

---

## 8. 固件版本

| 文件 | 版本 | 来源 |
|---|---|---|
| `librmcs-bootloader-c_board-debug.elf` | v3.3.0-beta.1 | https://github.com/Alliance-Algorithm/librmcs/releases/tag/v3.3.0b1 |
| `librmcs-firmware-c_board-3.3.0-beta.1-debug.dfu` | v3.3.0-beta.1 | 同上 |

> **为什么用 beta 而不是 stable 的 v3.2.0**：
> v3.2.0 是旧 API（`librmcs/agent/c_board.hpp`，没有 CAN/UART 描述符），
> 上位机侧是按新 API（`librmcs/board/c_board.hpp`）写的。
> **固件和 SDK 版本必须一致**，不一致连不上。

---

## 9. 【备用方案】暂时不烧 librmcs，继续用旧 C 板固件

如果这次上机时间紧、来不及把 NUC 整套跑通，可以**先不烧**，
继续用旧的「全部控制都在 C 板上跑」的固件。

但那份旧固件有一个**已知的致命 bug**：

> 上位机报文里的 `tracking`（是否锁定）标志位**没有被消费** ——
> `GetSCcmdtracking()` 只有定义、零调用，云台永远处于 `TRACKING`，
> 无条件跟随上位机给的绝对角。**丢目标后云台会大幅度甩、完全丢掉目标。**

复现路径：自瞄追踪装甲板 → 丢目标 → 云台满电流甩出去，并且速度环积分充满，
目标回来后还会二次过冲。

**修复指引**：`legacy-cboard-fix/README.md`

里面按文件给了**逐处可复制的代码**（照官方 `SRpp_RMUL2026` 实现）：

| # | 文件 | 改动 |
|---|---|---|
| 1 | `supervisory_computer_cmd.h` | 补 `GetSCcmdtracking()` / `GetScCmdGimbalValid()` 声明 |
| 2 | `usb_task.c` | 指令有效性判定 + 掉线冻结 + 报文长度校验 |
| 3 | `gimbal_yaw_pitch_direct.h` | 枚举 `DEAD` → `SEARCHING`；限速器字段 |
| 4 | `gimbal_yaw_pitch_direct.c` | 补回 `tracking → SEARCHING/TRACKING` 状态机 + **参考角速率限制** |
| 5 | `shoot_fric_trigger.c` | 开火门 `GetScCmdFire()` → `GetSCcmdtracking()` |

**`legacy-cboard-fix/` 里有什么**

| 文件 / 目录 | 说明 |
|---|---|
| `README.md` | 逐处可复制的代码 + 编译验证详情 |
| `sentry-cboard-tracking-fix.patch` | **推荐**。在 `rmul26_sentineil` 根目录 `git apply -p1 sentry-cboard-tracking-fix.patch` |
| `patched-files/` | 同样 6 个文件改好后的完整版本，直接覆盖也行 |
| `prebuilt/` | 打补丁后编出来的 `standard_tpye_c.hex`（可直接烧）/ `.axf` / `.map` |

**编译验证状态：✅ 通过**

已在 **Keil MDK-ARM v5.26（ARMCC，C99）** 上编译：

```
Program Size: Code=141116 RO-data=13864 RW-data=2364 ZI-data=68012
"standard_tpye_c\standard_tpye_c.axf" - 0 Error(s), 0 Warning(s).
```

（打补丁前 Code=140660 / ZI=68004，增量 +456 B / +8 B，F407 上可忽略。）

> ⚠️ 编译通过 != 实车验证。上车前**先把车架起来**（轮子离地）：
> ① 上档后云台原地停 1 秒再缓慢扫掠；
> ② 上位机发 tracking=1 时云台平滑转过去（不再瞬间甩）；
> ③ 拔 USB，100ms 后进入扫掠，而不是保持最后角度死顶。
>
> ⚠️ 而且它只是**兜底**。按 RMCS 架构，C 板刷 librmcs 之后是纯数据通道，
> 云台控制已经全部搬到 NUC —— **主修复在上位机侧**：
> 见 `../02-NUC部署/docs/AIM_SAFETY.md`。