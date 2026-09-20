# 02 · NUC 部署

把镜像装到 NUC 上跑起来。**不会影响 NUC 上原来的环境。**

---

## 0. 前置条件

- NUC 是 **amd64**（x86_64），已装 Docker
- NUC 和开发机在同一网络
- C 板已烧好 librmcs 固件（见 `../01-C板烧录/`）

检查：

```bash
# NUC 上
docker --version                           # 需要 20.10+
sudo systemctl status docker               # 要 running
uname -m                                   # 要 x86_64
```

---

## 1. 拷贝到 NUC

**整个 `02-NUC部署/` 目录一起拷过去**（里面除了镜像，还有源码和重编译脚本）：

```bash
# 开发机上（假设 NUC 用户是 spark，按实际改）
scp -r 02-NUC部署 spark@<nuc-ip>:~/sentry-rmcs-deploy
```

拷完 NUC 上的目录应该是：

```
~/sentry-rmcs-deploy/
├── sentry-rmcs-3.3.0b1-amd64-v2.tar.gz   ← Docker 镜像
├── src/                                    ← ROS2 源码（改代码只动这里）
├── rebuild.sh                              ← ★ NUC 上重编译（只编译，不自动启动）
├── sentry-safe-off.sh                      ← ★ 上电后第一道安全落闸
├── docker/                                 ← compose + 配置
└── docs/                                   ← 文档
```

---

## 2. 安装 + 启动（三步）

```bash
# NUC 上
cd ~/sentry-rmcs-deploy
chmod +x rebuild.sh docker/scripts/*.sh

# ① 加载镜像
gunzip -c sentry-rmcs-3.3.0b1-amd64-v2.tar.gz | docker load

# ② 编译 ROS2 工作区（只编译，不会自动启动容器）
./rebuild.sh

# ③ 先确认安全落闸文件存在
ls sentry-safe-off.sh

# ④ 显式启动安全模式（默认只启 bridge,imu,referee）
cd docker && docker compose up -d
```

> **为什么第 ② 步不能省**：`docker-compose.yml` 里挂了
> `../ws_install:/opt/sentry_ws/install:ro`。如果 `ws_install/` 是空的，
> 容器里就找不到任何节点，启动会报 `package 'sentry_bringup' not found`。
> 先跑一次 `rebuild.sh` 就有产物了。

---

## 3. 为什么不会干扰 NUC 原环境

| 措施 | 具体做法 |
|---|---|
| **不重名** | compose `name: sentryrmcs`，容器名固定 `sentry-rmcs` |
| **不占端口** | `network_mode: host` + `ROS_DOMAIN_ID` 隔离，**不映射任何 host 端口** |
| **不动 host 配置** | 不写 `/etc/udev`、不改 `daemon.json`、不装 host 包、不改 `~/.bashrc` |
| **USB 权限** | `privileged: true` + `- /dev:/dev`，**不需要写 udev 规则** |
| **ROS 隔离** | 容器自带完整 ROS2，默认 `ROS_DOMAIN_ID=42` |
| **数据独立** | 只有 `./data` 一个挂载点 |

> ⚠️ **如果 NUC 上原本就跑着 ROS2，一定要改 `.env` 里的 `ROS_DOMAIN_ID`。**
> 这是唯一可能串台的地方。

---

## 4. 验证

```bash
cd ~/sentry-rmcs-deploy/docker

docker compose ps                          # 容器在跑
docker compose logs -f sentry              # 看启动日志
docker compose exec sentry bash            # 进容器

# 进容器后
lsusb -d a11c:                             # 能看到 C 板
ros2 node list                             # 7 个节点
ros2 topic echo /sentry/board_status       # connected: true 就通了
ros2 topic echo /sentry/motors --once      # 电机有数据
```

期望的启动日志：

```
=== PolarBear Sentry RMCS 上位机启动 ===
[sentry_bridge]:      RMCS C Board opened → 9 个电机，下行 500 Hz
[imu_ekf]:            就绪（BMI088 ±6g / ±2000dps）
[chassis_controller]: 就绪：500 Hz，功率限制 45.0 W
[gimbal_controller]:  就绪：1000 Hz，pitch 限位 [-0.66, 0.24]
[shoot_controller]:   就绪：摩擦轮 -655 / 655 rad/s
[referee]:            就绪，等待 /sentry/referee/rx
[sentry_ui]:          就绪（robot_id=7）
```

---

## 5. 分步启动（第一次上车强烈建议）

全开之前先分步验证数据：

```bash
docker compose exec sentry bash

# 只启桥：确认 C 板通信
ros2 launch sentry_bringup sentry.launch.py enabled:=bridge

# 加姿态：确认 IMU
ros2 launch sentry_bringup sentry.launch.py enabled:=bridge,imu

# 加裁判：确认裁判系统
ros2 launch sentry_bringup sentry.launch.py enabled:=bridge,imu,referee

# 加云台：enable_output 仍为 false，零输出，可安全手转做方向检查
# 先看 ../docs/SAFETY_BRINGUP.md，确认 motor/imu 方向一致后再考虑打开输出。
ros2 launch sentry_bringup sentry.launch.py enabled:=bridge,imu,gimbal
```

---

## 6. 常用命令

```bash
docker compose logs -f sentry          # 实时日志
docker compose restart sentry          # 重启
docker compose down                    # 停止（保留镜像）
docker compose exec sentry bash        # 进容器
```

---

## 7. 调 PID

参数支持**热更新** —— `ros2 param set` 立刻生效，不用重启、不用重建镜像。

```bash
docker compose exec sentry bash
source /opt/sentry_ws/install/setup.bash

# 手动改
ros2 param set /chassis_controller wheel_vel_kp 0.8
# 控制器日志会打 [tuner] 确认

# 阶跃测试
sentry-tune step --loop chassis_wheel0 --amp 20 --duration 2 --out /tmp/w0.csv

# 自动搜索最优增益
sentry-tune autotune --loop chassis_wheel0 --node /chassis_controller \
    --prefix wheel_vel --kp 0.5,0.75,1.0 --ki 0,3e-5 --kd 0,3.7e-4 \
    --iters 9 --amp 20 --apply
```

> ⚠️ **注意增益现在是转矩域（N·m），不是原来的 raw 电流域。**
> `wheel_vel_kp: 0.74756` 对应原来的 `200`。
> 换算表见 `docs/RMCS_ALIGNMENT.md` 第三节。

完整工作流见 `docs/TUNING.md`。

---

## 8. 目录说明

```
02-NUC部署/
├── sentry-rmcs-3.3.0b1-amd64-v2.tar.gz ← Docker 镜像
├── rebuild.sh                          ← ★★ 改代码后跑这个（NUC 上编译，35 秒）
├── src/                                ← ★★ ROS2 源码（改代码只动这里）
│   ├── sentry_bridge/                  ← C 板通信桥（含 DBUS/SBUS 解析）
│   ├── sentry_control/                 ← 云台/底盘/射击/姿态解算
│   ├── sentry_referee/                 ← 裁判系统 + 选手端 UI
│   ├── sentry_msgs/                    ← 自定义消息
│   ├── sentry_bringup/                 ← launch + yaml 参数
│   └── sentry_tuner/                   ← 自动调参 CLI
├── docker/                             ← compose + 配置 + 脚本
│   ├── docker-compose.yml              ← 服务定义（已挂 ws_install）
│   ├── .env                            ← 改 ROS_DOMAIN_ID / 启动哪些节点
│   ├── entrypoint.sh                   ← 容器入口
│   ├── Dockerfile                      ← 【仅重建镜像用】
│   ├── rebuild.sh                      ← 与根目录那个同源
│   └── scripts/
│       ├── load-and-run.sh             ← 一键 load + up
│       ├── build.sh                    ← 【仅重建镜像用】
│       └── export-image.sh             ← 【仅重建镜像用】
├── ws_install/                         ← 编译产物（rebuild.sh 生成，别忘了它）
└── docs/                               ← 全部文档
    ├── AIM_SAFETY.md                  ← ★ 自瞄丢目标甩云台：事故分析与修复
    ├── ARCHITECTURE.md                ← 架构设计
    ├── MIGRATION.md                   ← 原 C 代码 → ROS2 对照表
    ├── RMCS_ALIGNMENT.md              ← 与 RMCS 的接口对齐 + 增益换算表
    ├── TUNING.md                      ← 调参工作流
    ├── VERIFICATION.md                ← 闭环审查报告（含已知问题）
    ├── REMOTE_FLASH.md                ← SSH 远程烧录
    └── FLASH_C_BOARD.md               ← C 板烧录详版
```

---

## 8.5 自瞄安全（★ 本次追加的修复）

实车反馈"追踪装甲板时丢目标 → 云台大幅度转动、完全丢掉目标"已修复。
**根因不在调参，而在旧 C 板代码删掉了 `tracking` 标志位的消费逻辑。**

NUC 侧现在的行为：

| 上游状态 | 云台 |
|---|---|
| `tracking=true` + 数值合法 + 报文新鲜 | `TRACKING`，**参考角按 `aim_max_slew_rad_s` 限速跟随** |
| `tracking=false` | `SEARCHING`，在 `search_range` 内以 `search_velocity` 正弦扫掠 |
| 报文超时（`command_timeout_sec`，默认 0.3s） | `SEARCHING`（不再朝旧目标顶） |
| 角度是 NaN / Inf / 越界（`\|yaw\|>4 rad` 或 `\|pitch\|>1.4 rad`） | 判脏帧 → `SEARCHING` |
| 开火请求但 `tracking=false` | **拒绝开火**（`require_tracking_to_fire`，默认 true） |

现场可用的排查手段：

```bash
docker compose exec sentry bash

# 看云台当前处于 TRACKING 还是 SEARCHING
ros2 topic echo /sentry/gimbal/state --field aim_mode

# 数值：0 = SEARCHING，1 = TRACKING

# 容器日志里会 1 秒节流提示具体原因
#   自瞄目标不可用 (stale / not_tracking / invalid / out_of_range) -> 进入搜索扫描
docker compose logs -f sentry | grep 自瞄

# 觉得限速太保守（自瞄跟不上小陀螺）就调大
ros2 param set /gimbal_controller aim_max_slew_rad_s 14.0

# 调车/检录时临时关掉开火锁定门（⚠️ 比赛前记得改回 true）
ros2 param set /shoot_controller require_tracking_to_fire false
```

> ⚠️ **最容易白改的一点**：如果自瞄（NUC 侧）从来不把 `tracking` 置 `false`，
> 那控制器这边加再多门也会被绕过。丢目标时**必须** `tracking = false`，
> 而且**不要**把角度字段置 0（`0 rad` 是合法角度，会被理解成"转正前方"）。

完整分析、证据链、参数标定建议、给自瞄侧的对接要求见
**`docs/AIM_SAFETY.md`**。

---

## 8.8 ★ 改代码后的工作流（**不用重建镜像**）

这是本次交付**最重要的流程改进**。以前改一行代码要「开发机编译 → 打包镜像(305MB) → 传 NUC」，
现在只要 **35 秒、传 0.5 MB**。

### 为什么可以这样

运行时镜像里**本来就有**完整的编译工具链：

```
g++ 13.3.0  ·  cmake  ·  colcon  ·  librmcs 头文件与库(/opt/librmcs)
```

所以直接把同一个镜像当**编译器**用，把源码和产物挂载进去即可。

### 三种改动，三种流程

| 你改什么 | 重建镜像? | 传多少 | 怎么做 | 耗时 |
|---|---|---|---|---|
| **调 PID / 改参数值** | ❌ | **0** | `ros2 param set`（热更新） | 立即 |
| **改 NUC 侧 ROS2 代码** | ❌ | **0.5 MB** | `./rebuild.sh`（只编译） | **~35 秒** |
| **刷 C 板固件** | ❌ | **120 KB** | `dfu-util -D xxx.dfu` | ~10 秒 |
| 改 `Dockerfile` / 装新 apt 包 / 换 ROS 版本 | ✅ | 305 MB | 重建镜像 | ~10 分钟 |

### 改 NUC 侧代码的标准流程

```bash
# 开发机：只传源码（0.5 MB）
scp -r sentry-rmcs/ros2_ws/src/* spark@<nuc-ip>:~/sentry-rmcs-deploy/src/

# NUC：只编译（35 秒，不启动容器）
cd ~/sentry-rmcs-deploy && ./rebuild.sh

# 想全量重编时
./rebuild.sh --clean

# 确认 enable_output=false 且完成方向检查后，才显式启动
# cd docker && docker compose up -d --force-recreate
```

`rebuild.sh` 做的事：

```
docker run --rm                                          # 用运行时镜像当编译器
    -v $DEPLOY/src:/ws/src:ro                            # 源码（只读挂载）
    -v $DEPLOY/ws_install:/ws/install                    # 产物 → 宿主
    -v sentry_build_cache:/ws/build                      # 增量缓存（命名卷，不丢）
    -v sentry_log_cache:/ws/log
    --entrypoint bash <镜像> -lc 'colcon build ...'
# 安全默认到此结束，不自动启动容器
```

### 为什么必须显式 `up -d`

产物是**挂载**进去的，容器运行中不会自动加载新二进制。
确认安全门后，显式执行 `docker compose up -d --force-recreate`；
不要依赖旧的 `restart` 流程。

### 改了参数（yaml）怎么办

`src/sentry_bringup/config/sentry.yaml` 也在源码里，跑一次 `./rebuild.sh` 就会
重新安装到 `ws_install/`，容器起来就是新值。

> 只是临时试参数的话不用重新编译 —— `ros2 param set` 立刻生效，重启才丢。

---

## 8.9 遥控器协议（⚠️ 必须对上）

`docker/.env` 或 `src/sentry_bringup/config/sentry.yaml` 里有：

```yaml
sentry_bridge:
  ros__parameters:
    rc_protocol: 1     # 0 = DBUS(DT7, 18 字节)，1 = SBUS(ET08A / AT9S PRO, 25 字节)
```

| 你的遥控器 | `rc_protocol` |
|---|---|
| **ET08A**（本车，`__RC_TYPE == RC_ET08A`） | **1** |
| AT9S PRO / HT8A（SBUS） | 1 |
| DT7 / 原厂接收机（DBUS） | 0 |

**填错的症状**：`/sentry/remote_control` 里 `online: false`，且
`ch` 是一堆乱跳的值（比如 `[-1009, 639, 895, 897]`），
而 `mouse_x` 出现 `16391` 这种离谱数字。

原因是 SBUS 帧的 **byte 0 是起始字节 `0x0F`**，数据从 **byte 1** 开始
（DBUS 没有起始字节）。不跳过就会整体错位一个字节。

验证：

```bash
docker exec sentry-rmcs bash -lc \
  "source /opt/sentry_ws/install/setup.bash && ros2 topic echo /sentry/remote_control --once"
# 期望：online: true，ch 全在 ±660 内，拨杆 s 是 1/2/3
```

---
## 9. 出问题怎么办

| 现象 | 处理 |
|---|---|
| `docker: command not found` | NUC 上没装 Docker |
| `找不到 docker compose` | 装 compose v2：`sudo apt install docker-compose-v2` |
| 容器起来但 `lsusb` 看不到板子 | 检查 compose 的 `privileged: true` 和 `- /dev:/dev` |
| `No compatible device found` | C 板固件版本不匹配（要 v3.3.0-beta.1），或板子没插好 |
| 电机不动 | 遥控器在安全档（下档），或 NUC 节点没起 |
| 自瞄不跟目标 / 一直扫 | `tracking` 没置 1，或报文超时 —— `docker compose logs -f sentry \| grep 自瞄` 看原因 |
| 云台丢目标时还是甩 | 把 `aim_max_slew_rad_s` 调小（默认 10 rad/s），见 `docs/AIM_SAFETY.md` |
| 小陀螺转起来自瞄跟不上 | `aim_max_slew_rad_s` 调**大**，必须 > `chassis_controller.spin_velocity`（默认 6 rad/s） |
| 和 NUC 上原有 ROS2 串台 | 改 `.env` 的 `ROS_DOMAIN_ID` |

更多排查见 `docs/VERIFICATION.md`。