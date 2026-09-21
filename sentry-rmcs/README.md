# Polar Upper Computer Control · RMCS Sentry Migration

把深北莫北极熊战队的哨兵电控，从「**C 板跑全部控制**」迁移到 RMCS 的
「**NUC 跑全部控制，C 板退化成数据管道**」架构。

---

## 一、这套东西是什么

```
┌──────────── NUC (Ubuntu + Docker) ─────────────────────────────┐
│  容器 sentry-rmcs                                              │
│    ROS2 Jazzy + librmcs SDK                                    │
│                                                                │
│    ├─ sentry_bridge    ←→ USB ↔ C 板（CAN/IMU/DBUS 收发）      │
│    ├─ (下一页) chassis / gimbal / shoot / imu_ekf / referee    │
│    └─ (复用) 你们已有的 sentry_ws 决策 / 导航 / 视觉            │
└────────────────────────────────────────────────────────────────┘
                            ↕ USB 2.0 FS
┌──────────────── C 板 (STM32F407) ──────────────────────────────┐
│  librmcs c_board 固件（官方预编译）                             │
│  裸机、无 RTOS、无控制逻辑                                       │
│  CAN1 / CAN2 · USART1 / USART3 / USART6 · BMI088 · PWM×7       │
│  看门狗 · TinyUSB DFU 固件升级                                  │
└────────────────────────────────────────────────────────────────┘
```

**和原方案最大的区别**：C 板上不再有任何 PID、姿态解算、状态机。
这些全部搬到 NUC 的 ROS2 节点里跑，C 板只做总线的搬运工。

---

## 二、两个交付物

| 交付物 | 位置 | 说明 |
|---|---|---|
| **NUC 的 Docker 环境** | `docker/` | `docker load` 之后直接 `compose up`，不动 NUC 原环境 |
| **C 板固件** | `firmware/c_board/` | librmcs 官方 c_board 固件（预编译 .dfu + bootloader） |

---

## 三、快速开始

### 1. 烧 C 板

见 [`docs/FLASH_C_BOARD.md`](docs/FLASH_C_BOARD.md)。

> ⚠️ **烧之前务必先备份原来的固件**。烧了 librmcs 之后 C 板就不再是
> StandardRobotpp 了，整机控制全部依赖 NUC。回退方法也写在那个文档里。

### 2. 在开发机构建镜像

```bash
cd docker
./scripts/build.sh                 # x86_64
./scripts/build.sh --arm64         # 若 NUC 是 ARM（Jetson / RK3588 等）
```

### 3. 打包并拷到 NUC

```bash
./scripts/export-image.sh          # 产出 dist/sentry-rmcs-<版本>-<架构>.tar.gz
scp dist/sentry-rmcs-*.tar.gz <user>@<nuc-ip>:~/
```

### 4. 在 NUC 上启动

```bash
# 把 docker/ 整个目录也拷过去（compose 和 .env 在里面）
scp -r docker <user>@<nuc-ip>:~/sentry-rmcs-docker

# NUC 上：
cd ~/sentry-rmcs-docker
./scripts/load-and-run.sh ~/sentry-rmcs-*.tar.gz
```

启动后：

```bash
docker compose logs -f sentry              # 看日志
docker compose exec sentry bash            # 进容器
docker compose exec sentry lsusb -d a11c:  # 确认 C 板在线
docker compose exec sentry ros2 topic list # 看话题
```

---

## 四、为什么不会干扰 NUC 上原来的环境

这几条是硬性约束，写死在 `docker-compose.yml` 和脚本里：

| 措施 | 做法 |
|---|---|
| 不重名 | compose `name: sentryrmcs`，容器名固定 `sentry-rmcs` |
| 不占端口 | `network_mode: host` + `ROS_DOMAIN_ID` 隔离，不 map 任何 host 端口 |
| 不动 host 配置 | 不写 `/etc/udev`、不改 `daemon.json`、不装 host 包、不改 `~/.bashrc` |
| USB 权限 | 用 `privileged: true` + `- /dev:/dev`，**不需要写 udev 规则** |
| ROS 隔离 | 容器自带 ROS2，默认 `ROS_DOMAIN_ID=42`（可在 `.env` 改） |
| 独立数据 | 只有 `./data` 一个挂载点，日志不出容器 |

> 如果 NUC 上原本就跑着 ROS2，**一定要改 `.env` 里的 `ROS_DOMAIN_ID`**，
> 这是唯一可能串台的地方。

---

## 五、目录结构

```
sentry-rmcs/
├─ README.md                      ← 本文件
├─ docs/
│  ├─ ARCHITECTURE.md             ← 架构与迁移设计
│  ├─ AIM_SAFETY.md               ← ★ 自瞄丢目标甩云台：事故分析与修复
│  ├─ FLASH_C_BOARD.md            ← C 板烧录 / 回退
│  ├─ MIGRATION.md                ← 控制逻辑迁移对照表（C → ROS2）
│  ├─ RMCS_ALIGNMENT.md           ← 与 RMCS 的接口/量纲对齐
│  ├─ REMOTE_FLASH.md             ← SSH 远程烧录
│  ├─ TUNING.md                   ← 自动调参
│  └─ VERIFICATION.md             ← 闭环审查报告
├─ firmware/
│  ├─ c_board/                    ← 官方预编译固件
│  └─ tools/                      ← 烧录脚本
├─ docker/
│  ├─ Dockerfile                  ← 三阶段：librmcs → ROS2 工作区 → runtime
│  ├─ docker-compose.yml
│  ├─ .env
│  ├─ entrypoint.sh
│  └─ scripts/{build,export-image,load-and-run}.sh
└─ ros2_ws/src/
   ├─ sentry_msgs/                ← 话题定义
   ├─ sentry_bridge/              ← librmcs ↔ ROS2 硬件桥
   └─ sentry_bringup/             ← launch + 参数
```

---

## 六、接口速查

### 硬件桥发布的

| 话题 | 类型 | 内容 |
|---|---|---|
| `/sentry/motors` | `sentry_msgs/DjiMotorStateArray` | 9 个电机的角度/速度/转矩/温度 |
| `/sentry/imu` | `sentry_msgs/ImuSample` | BMI088 原始 accel/gyro + 板端时间戳 |
| `/sentry/remote_control` | `sentry_msgs/RemoteControl` | DBUS 遥控器解析结果 |
| `/sentry/board_status` | `sentry_msgs/BoardStatus` | 连接状态 + 收发包速率 |
| `/sentry/uart2/rx` / `tx` | `std_msgs/UInt8MultiArray` | 板间通信口（C 板 USART3）原始字节透传 |
| `/sentry/referee/rx` / `tx` | `std_msgs/UInt8MultiArray` | 裁判系统串口原始字节透传 |

### 硬件桥订阅的

| 话题 | 类型 | 内容 |
|---|---|---|
| `/sentry/motor_commands` | `sentry_msgs/MotorCommandArray` | 每个电机的目标转矩（N·m，已折算到输出端） |

> 上层控制器给的是**输出端转矩 N·m**，不是 CAN 原始电流。
> 转矩常数、减速比、编码器零点都封在 `sentry_bridge/src/dji_motor.hpp` 里，
> 换电机只改那一个文件。

### ⚠️ 下行是转矩，不是电流

`MotorCommand.control_torque` 是**输出端转矩 (N·m)**，不是 CAN 原始电流。
这是对齐 RMCS 的做法：raw ↔ SI 的换算全部封在 `sentry_bridge` 里。

- 量程由 bridge 按型号自动限幅（M3508@14 = ±4.374 N·m，GM6020 = ±2.223 N·m …）
- **NaN 表示"无效/不要动"**，bridge 会把它变成 0 电流
- 反馈无效时 `/sentry/motors` 的 `angle/velocity/torque` 输出 NaN，控制器必须检查

PID 增益因此是**转矩域**的（例如 `wheel_vel_kp: 0.74756` 而不是 `200`）。
换算表见 **[`docs/RMCS_ALIGNMENT.md`](docs/RMCS_ALIGNMENT.md)** 第三节。

### 当前电机布局（`board_bridge_node.cpp` 的 `make_default_layout()`）

| CAN | 电机 | 类型 | ID | 减速比 | 反向 |
|---|---|---|---|---|---|
| 1 | chassis_lf / lb / rb / rf | M3508 | 1/2/3/4 | 14 | rb, rf |
| 2 | friction_l / r | M3508 | 1/2 | 1 | r |
| 2 | trigger | M2006 | 3 | 1 | ✓ |
| 2 | gimbal_yaw / pitch | GM6020 | 1/2 | 1 | — |

---

## 七、依赖与许可

| 组件 | 许可 |
|---|---|
| [librmcs](https://github.com/Alliance-Algorithm/librmcs) | **GPL-3.0** |
| ROS2 Jazzy | Apache-2.0 |
| 本仓库 | GPL-3.0-or-later |

因为链接了 GPL-3.0 的 librmcs，**本仓库以及所有链接它的 ROS2 节点都必须是
GPL-3.0**。如果将来需要闭源部分代码，必须把 librmcs 换成自研实现
（设计参考 `docs/ARCHITECTURE.md` 里记的接口契约）。

---

## 八、当前进度

- [x] 确认哨兵硬件基线（RMUL2026 分支 / `robot_param_sentineil.h`）
- [x] 选定 C 板固件方案（librmcs c_board v3.3.0b1，官方预编译）
- [x] Docker 环境（三阶段构建 + 独立 compose + 导入导出脚本）
- [x] `sentry_msgs` —— 13 个话题定义
- [x] `sentry_bridge` —— 硬件桥（CAN 双向 + IMU + DBUS + 裁判串口透传）
- [x] `imu_ekf` —— 四元数 EKF 姿态解算（从 `IMU_solve.c` 移植）
- [x] `chassis_controller` —— 全向轮 + 速度环 + 小陀螺 + 功率限制
- [x] `gimbal_controller` —— yaw/pitch 双环 + 搜索/跟踪模式
- [x] `shoot_controller` —— 摩擦轮 + 拨弹 + 防堵转 + 热量管理
- [x] `referee` —— 裁判系统流式解帧
- [x] `sentry_ui` —— 选手端 UI 绘制
- [x] **参数热更新**（`ros2 param set` 立刻生效，不是静默失效）
- [x] **`sentry-tuner`** —— PID 辨识 / 自动调参工具（SSH 远程可用）
- [x] **远程烧录** —— SSH + dfu-util，不用碰板子（`docs/REMOTE_FLASH.md`）
- [x] **闭环审查** —— 双代理独立审查，修掉 4 个 P0 + 14 个 P1（`docs/VERIFICATION.md`）
- [x] **单元测试** —— 锁死 CAN ID 映射与单位口径（13 个用例）
- [x] **与 RMCS 接口对齐** —— 下行改转矩、NaN 约定、板间通信（`docs/RMCS_ALIGNMENT.md`）
- [ ] **实车联调**（见 `docs/VERIFICATION.md` 第 5 节）
- [ ] 接入 `sentry_ws` 的决策 / 导航 / 视觉（`/sentry/command` 已就绪）

### 上车前必做

1. 验证 **USB 拔掉后电机是否失能**（librmcs 看门狗行为）—— 最重要的安全项
2. 校对 `gimbal_controller.yaw_mid` / `pitch_mid`（不同车机械零位不同）；pitch 方向/零位/限位已实测标定，见 [docs/PITCH_SIGN_CALIBRATION.md](docs/PITCH_SIGN_CALIBRATION.md)（水平位电机关 ≈2.633，配置 `pitch_mid=2.732`、限位 [-0.66,+0.24] 均在机械行程内）
3. 先用 `enabled:=bridge,imu` 只启这两个节点，确认数据正常再加控制器
4. 遥控器握在手里，第一次上电用最低速度试

```bash
# 分步启动，便于排查
ros2 launch sentry_bringup sentry.launch.py enabled:=bridge,imu,referee
ros2 launch sentry_bringup sentry.launch.py enabled:=bridge,imu,chassis
# 全开
ros2 launch sentry_bringup sentry.launch.py
```

---

## 九、PID 远程调参

参数支持**热更新** —— `ros2 param set` 立刻生效，不用重启节点、不用重建镜像。

```bash
# 手动改一个增益
ros2 param set /chassis_controller wheel_vel_kp 250.0
# 控制器日志会打 [tuner] 驱动轮增益 kp=250.000 ... 确认已生效

# 阶跃响应测试（注入信号 → 记录 → 算指标）
sentry-tune step --loop chassis_wheel0 --amp 50 --duration 2 --out /tmp/w0.csv
#   指标: RMSE=4.79  超调=0.0%  上升=52ms  稳定=94ms  静差=0.000  振荡=0.000

# 全自动搜索最优增益
sentry-tune autotune --loop chassis_wheel0 --node /chassis_controller \
    --prefix wheel_vel --kp 100,200,300,400 --ki 0,0.01,0.05 --kd 0,0.1,0.3 \
    --iters 12 --amp 50 --apply
```

**通过 SSH 从开发机调**：
```bash
sentry() { ssh <user>@<nuc-ip> "docker exec -it sentry-rmcs bash -lc '$*'"; }
sentry 'ros2 param set /gimbal_controller yaw_angle_kp 18.0'
sentry 'sentry-tune step --loop gimbal_yaw_angle --amp 0.3 --duration 2'
```

完整工作流（含安全须知、环名对照、常见问题）见 **[`docs/TUNING.md`](docs/TUNING.md)**。

---

## 十、远程烧录

C 板插在 NUC 上，**不用碰板子**就能烧：`dfu-util -e` 让 app 自己软重启进 bootloader。

```bash
export SENTRY_NUC=user@192.168.1.100
./firmware/tools/remote-flash.sh --list    # 看板子状态
./firmware/tools/remote-flash.sh           # 烧镜像自带固件
```

Windows 用 `remote-flash.ps1`。完整说明见 **[`docs/REMOTE_FLASH.md`](docs/REMOTE_FLASH.md)**。

---

## 十一、验证与已知问题

两个独立子代理对全部代码做了逐行审查并比对 StandardRobotpp 原实现，
发现并修复了 **4 个 P0 + 14 个 P1**。完整报告见 **[`docs/VERIFICATION.md`](docs/VERIFICATION.md)**。

### ★ 自瞄安全（2026-09-20 追加）

实车反馈"追踪装甲板时丢目标 → 云台大幅度转动、完全丢掉目标"已定位并修复。

**根因**：实车那份 C 板 fork（`rmul26_sentineil`）把上位机报文的
`tracking`（是否锁定）标志位的消费逻辑**整条删掉了** ——
`GetSCcmdtracking()` 只有定义、零调用，云台 `aim_mode` 稳态永远是 `TRACKING`，
无条件跟随上位机给的绝对角。丢目标后角度阶跃 → 角度环瞬间顶到 13 rad/s
→ 角速度环满电流 30000 → 甩；甩的过程中速度环积分充满 → 目标回来还会二次过冲。

**修复**（本仓库 NUC 侧已实现）：

| 措施 | 说明 |
|---|---|
| `sentry_control/target_gate.hpp` | 新鲜度 / tracking / gimbal_valid / NaN / Inf / 越界 全部过一遍，不过就退回 SEARCHING |
| **参考角速率限制 + 力矩变化率限制** | 参考角按 `aim_max_slew_rad_s`（yaw 6.0 / pitch 3.0）爬过去，输出力矩按 `max_torque_slew_nm_s`（默认 4 N·m/s）限速率。阶跃激励在重力/静摩擦大的 pitch 轴上会造成"攒力-挣脱-砸回"卡顿，两条限速都必须生效 |
| NaN 不再被"修"成 0 | 0 rad 是合法角度，把 NaN 改成 0 等于命令云台转向正前方；现在整帧判无效 |
| 搜索扫描修好 | 旧版把 `search_rate` 当相位速率用，峰值只有 0.018 rad/s（≈1°/s，等于不扫）；现参数为 `search_velocity`（峰值角速度 rad/s）/ `search_range`（半幅 rad）/ `search_hold_sec` |
| 射击加锁定门 | `require_tracking_to_fire`（默认 true），没锁定不打弹 |

完整分析、证据链、参数标定建议、以及**给自瞄侧的对接要求**见
**[`docs/AIM_SAFETY.md`](docs/AIM_SAFETY.md)**。

> ⚠️ **最容易白改的一点**：如果自瞄（NUC 侧）从来不把 `tracking` 置 `false`，
> 那控制器这边加再多门也会被绕过。丢目标时**必须** `tracking = false`，
> 而且**不要**把角度字段置 0。

其中三个曾导致实车必挂：

| 问题 | 后果 |
|---|---|
| GM6020 反馈被 M3508 分支吞掉 | **云台满输出顶限位** |
| 底盘反馈与设定相差 14 倍 | 底盘剧烈振荡 |
| 轮 3/4 凭空多一次反号 | 该两轮正反馈 |

以及两个安全底线问题：**指令看门狗**（控制节点崩溃后不再保持最后电流）、
**DBUS 失效保护**（发射机断电走安全档而不是中档）。

```
$ /opt/sentry_ws/install/lib/sentry_bridge/test_dji_motor      # 14 tests
$ /opt/sentry_ws/install/lib/sentry_control/test_unit_chain    # 11 tests
# 合计 25 个 gtest 用例（本地容器实测 14 + 11，全过）
```

### ⚠️ 上车前必做

1. **云台反馈源**：已按原车对齐（`angle_feedback_source`/`velocity_feedback_source` 都是 `imu`，位置环用锁零位后的 IMU 角 + 启动锁存零位），但**增益仍需实车分级复标**；pitch 从最大俯角抬不起来是重力负载问题，先做 `pitch-id` 重力前馈辨识再放大 `max_gimbal_torque`
2. **`yaw_mid` / `pitch_mid` / pitch 限位**：~~坐标系变了，必须整车重新标定~~ → 已实测（2026-09-21）：坐标系与原车逐项一致，**pitch 正数 = 低头**，行程 1.28 rad，现有 `pitch_mid=2.732` 与限位 `[-0.66,+0.24]` 都在机械行程内、**不需要改**，详见 [docs/PITCH_SIGN_CALIBRATION.md](docs/PITCH_SIGN_CALIBRATION.md)
3. **USB 拔掉后电机是否失能**：librmcs 的 IWDG 是 MCU 看门狗，不是"NUC 失联断电机"，
   真正的兜底是电调自身 CAN 超时（约 1s）—— 必须实测

> ⚠️ 调参会真的动电机。先架起来（轮子离地）、幅度从小到大、手放遥控器上。
> 注入有三层保护：`enable=false` 走正常控制、控制器侧 1 秒看门狗、控制器自身的限幅。