# SSH 远程调参工作流

本文回答：**怎么通过 SSH 连到 NUC，把 PID 调出来。**

---

## 0. 前提：这套东西为什么能远程调

三个改动让"远程调 PID"从不可能变成可能：

| 原来 | 现在 |
|---|---|
| PID 在 C 板，改参数要 Keil 编译 + 烧录 | PID 在 NUC，改参数是 `ros2 param set` |
| **参数改了但不生效**（静默失效） | 控制器注册了 `on_set_parameters_callback`，**改了立刻生效** |
| 没有激励、没有记录，只能靠手感 | `sentry-tune` 注入测试信号、记录响应、算指标、自动搜索 |

---

## 1. SSH 连上 NUC

NUC 跑 Ubuntu，容器在它上面。所以是 **SSH 到 NUC 宿主机**，再用 `docker exec` 进容器。

### 1.1 NUC 侧准备（一次性）

```bash
# 在 NUC 上
sudo apt install -y openssh-server
sudo systemctl enable --now ssh
ip a | grep 'inet '          # 记下 NUC 的 IP

# 建议配免密（在开发机上做）
ssh-keygen -t ed25519 -C "polarbear-sentry"
ssh-copy-id <user>@<nuc-ip>
```

验证：
```bash
ssh <user>@<nuc-ip> 'echo ok'
```

### 1.2 连上之后进容器

```bash
# 一个函数，方便反复用；加到开发机的 ~/.bashrc 里
sentry() {
  ssh <user>@<nuc-ip> "docker exec -it sentry-rmcs bash -lc '$*'"
}

# 试试
sentry 'source /opt/sentry_ws/install/setup.bash && ros2 node list'
```

> 注意：`docker exec` 默认**不会** source 我们的工作区，
> 所以命令里要带上 `source /opt/sentry_ws/install/setup.bash`。
> 或者直接 `docker exec -it sentry-rmcs bash`，entrypoint 已经 source 好了。

更省事的写法（推荐）：把 source 塞进容器里的 bashrc。

```bash
sentry 'echo "source /opt/sentry_ws/install/setup.bash" >> ~/.bashrc'
```

之后就能：
```bash
sentry 'ros2 node list'
```

---

## 2. 调参前先确认链路

```bash
# 1. C 板在不在
sentry 'lsusb -d a11c:'

# 2. 节点在不在
sentry 'ros2 node list'
# 期望看到：/sentry_bridge /imu_ekf /chassis_controller /gimbal_controller
#           /shoot_controller /referee /sentry_ui

# 3. 电机有没有数据
sentry 'ros2 topic echo /sentry/motors --once'

# 4. 看一下有哪些环能调（这一步很关键）
sentry 'ros2 topic echo /sentry/test/loop_response --once'
```

第 4 步会打印类似：
```
loop: chassis_wheel0
setpoint: 0.0
feedback: 0.0
output: 0.0
```

**如果这条一直没有输出**，说明控制器没在发（可能没收到电机数据），先解决数据问题再调参。

---

## 3. 可调的环名一览

| 环名 | 单位 | 说明 |
|---|---|---|
| `chassis_wheel0` .. `chassis_wheel3` | rad/s（电机侧） | 四个驱动轮速度环 |
| `gimbal_yaw_angle` | rad | 云台 yaw 角度环 |
| `gimbal_yaw_vel` | rad/s | 云台 yaw 角速度环 |
| `gimbal_pitch_angle` | rad | 云台 pitch 角度环 |
| `gimbal_pitch_vel` | rad/s | 云台 pitch 角速度环 |
| `shoot_friction_l` / `shoot_friction_r` | rad/s | 摩擦轮速度环 |
| `shoot_trigger` | rad/s | 拨弹盘速度环 |

对应的参数前缀：

| 环 | 节点 | 参数前缀 |
|---|---|---|
| `chassis_wheel0..3` | `/chassis_controller` | `wheel_vel` |
| `gimbal_yaw_angle` | `/gimbal_controller` | `yaw_angle` |
| `gimbal_yaw_vel` | `/gimbal_controller` | `yaw_velocity` |
| `gimbal_pitch_angle` | `/gimbal_controller` | `pitch_angle` |
| `gimbal_pitch_vel` | `/gimbal_controller` | `pitch_velocity` |
| `shoot_friction_*` | `/shoot_controller` | `friction` |
| `shoot_trigger` | `/shoot_controller` | `trigger` |

> ⚠️ **QoS 契约：`/sentry/test/loop_response` 是 `best_effort` 发布**
> （发布端 `tunable.hpp` 用 `rclcpp::QoS(200).best_effort()`）。
> 订阅端**必须也用 `ReliabilityPolicy.BEST_EFFORT`**：
> RELIABLE 订阅者 + BEST_EFFORT 发布者在 DDS 里**不兼容，一条都收不到**，
> 表现是 `sentry-tune` 一直等不到 `loop_response`（但话题名、节点名全对）。
> 这也是"等不到 loop_response"最常见的第二种原因（第一种是控制器没在发，见第 9 节）。
> rclpy 写法：`QoSProfile(depth=200, reliability=ReliabilityPolicy.BEST_EFFORT)`。

---

## 4. 手动调参（想自己看着调的时候）

```bash
# 改一个增益，立刻生效，控制器日志会打 [tuner] 确认
sentry 'ros2 param set /chassis_controller wheel_vel_kp 250.0'
sentry 'ros2 param set /chassis_controller wheel_vel_ki 0.02'
sentry 'ros2 param set /gimbal_controller yaw_angle_kp 18.0'

# 看当前值
sentry 'ros2 param get /chassis_controller wheel_vel_kp'

# 看控制器的实时日志（会打出每次更新的增益）
sentry 'docker logs -f sentry-rmcs'   # 或者 docker compose logs -f
```

**注意**：改的只是在内存里。重启节点会回到 `sentry.yaml` 的值。
调好之后要把最终值写进 yaml（见第 7 节）。

> ⚠️ **不是所有参数都能热更新**。只有注册了 `params_.on(...)` 的参数，
> `param set` 才会真正改变控制逻辑；**没注册的参数 `param set` 会返回成功、
> 值也变了、但节点内部用的还是旧值**（静默失效）。
> 清单见 `SAFETY_BRINGUP.md` 第 9 节 —— 那几个只能改 yaml + 重启容器。

---

## 5. 自动调参

### 5.1 阶跃响应（最常用）

```bash
sentry 'sentry-tune step --loop chassis_wheel0 --amp 50 --duration 2 --out /tmp/w0.csv'
```

输出：
```
==> 阶跃  loop=chassis_wheel0 amp=50.0 duration=2.0s
    已保存 812 点到 /tmp/w0.csv
    指标: n=812  RMSE=4.79  超调=0.0%  上升=52ms  稳定=94ms  静差=0.000  振荡=0.000
```

指标含义：

| 指标 | 看什么 |
|---|---|
| **上升时间** | 响应快不快。太大 → 加 kp |
| **超调** | 冲过头多少。太大 → 减 kp / 加 kd |
| **稳定时间** | 多久稳下来 |
| **静差** | 稳态误差。不为 0 → 加 ki |
| **振荡** | 尾段标准差。大 → 减 kp / 加 kd |
| **RMSE** | 综合误差，最直观 |

### 5.2 方波 / 扫频

```bash
# 方波：看反复阶跃下的表现
sentry 'sentry-tune square --loop gimbal_yaw_angle --amp 0.3 --freq 0.5 --duration 6 --out /tmp/g.csv'

# 扫频：拿 CSV 做 FFT 可得频率特性（找机械谐振点很有用）
sentry 'sentry-tune chirp --loop gimbal_yaw_vel --amp 20 --f0 0.5 --f1 30 --duration 15 --out /tmp/chirp.csv'
```

### 5.3 全自动搜索

```bash
sentry 'sentry-tune autotune \
    --loop chassis_wheel0 \
    --node /chassis_controller \
    --prefix wheel_vel \
    --kp 100,200,300,400 \
    --ki 0,0.01,0.05 \
    --kd 0,0.1,0.3 \
    --iters 12 \
    --amp 50 \
    --duration 1.5 \
    --target-overshoot 15 \
    --apply'
```

它会：
1. 按候选组合逐个设置增益（**轮转铺开在 kp 上**，不会只试最小 kp）
2. 每个组合跑一次阶跃，记录并算指标
3. 用代价函数 `w_rise·上升 + w_steady·静差 + w_osc·振荡 + 超调惩罚` 排序
4. 打印前 5 名
5. `--apply` 时把最优值写回，并打印要填进 yaml 的行

代价函数的权重可以在 `sentry_tuner/tuner.py` 的 `cost_of()` 里改。

---

## 6. 安全

这套东西能动电机，**必须**按下面的顺序来：

1. **先架起来**：轮子离地、云台空载、摩擦轮别装弹
2. **幅度从小到大**：`--amp` 先给额定值的 20%
3. **一只手在遥控器上**：下档随时能让电机失能
4. **看门狗是兜底的**：tuner 挂了、SSH 断了，控制器 1 秒内自动停止注入
5. **别在自动调参时走开**

注入的安全机制（三层）：
- `LoopSignal.enable=false` 时完全不注入，走正常控制
- 控制器侧 1 秒看门狗：收不到信号就自动关掉注入
- 注入值仍会被控制器自己的限幅钳住（电流限幅、云台角度限位）

---

## 7. 调完之后：持久化

### 7.1 只改参数：改 yaml → 同步 → 重启容器

参数改在内存里，重启就没了。要固化：

```bash
# 1. 在开发机改 yaml
notepad sentry-rmcs\ros2_ws\src\sentry_bringup\config\sentry.yaml

# 2. 同步源码并在 NUC 上 colcon build（不重建镜像、不传镜像）
.\nuc.ps1 push

# 3. 启动 / 重启容器让参数生效（push 默认只编译、不启动容器）
.\nuc.ps1 start

# 4. 复核：确认生效的是你写的那个值，而不是代码里的默认值
.\nuc.ps1 params gimbal_controller
```

### 7.2 只有改 Dockerfile / 依赖才需要重建镜像

| 改动类型 | 需要重建镜像？ | 传输量 | 耗时 |
|---|---|---|---|
| 调 PID / 改 yaml 参数 | ❌ | ~0（改完 `.\nuc.ps1 start` 重启容器） | 立即 |
| 改 ROS2 C++/Python 代码 | ❌ | 0.5 MB | ~40 秒（`.\nuc.ps1 push`） |
| 改 C 板固件 | ❌ | 120 KB | ~10 秒（走 dfu-util） |
| 改 Dockerfile / 系统依赖 | ✅ | 305 MB | ~10 分钟 |

原因：运行时镜像里本来就有 `g++` / `cmake` / `colcon` / `librmcs`，
`docker-compose.yml` 把 `../ws_install` 挂到 `/opt/sentry_ws/install`，
所以直接把镜像当编译器用就够了（详见 `VERIFICATION.md` 第 8.6 节）。

```bash
# 只有这一种情况才重建镜像（在开发机上）：
cd sentry-rmcs/docker
./scripts/build.sh && ./scripts/export-image.sh

# 传到 NUC 后 load + up
scp dist/sentry-rmcs-*.tar.gz <user>@<nuc-ip>:~/
ssh <user>@<nuc-ip> 'docker load -i ~/sentry-rmcs-*.tar.gz && cd ~/sentry-rmcs-deploy/docker && docker compose up -d'
```

> 注：`docker/scripts/load-and-run.sh` 做的是同样的事，但它必须按仓库布局运行
> （脚本内部 `cd "$(dirname "$0")/.."`）。NUC 的 `~/sentry-rmcs-deploy/` 里只有
> `docker/`、`rebuild.sh`、`sentry-safe-off.sh` 和 `src/`（`.\nuc.ps1 push` 只推这些），
> **没有 `scripts/`** —— 所以在 NUC 上用上面那两行更省事。

> ⚠️ 第 1 步里"复核生效值"那一条**不能省**。yaml 里写了但参数名拼错 /
> 节点名对不上 / 参数文件没加载时，节点会安静地继续用 `declare_parameter`
> 的默认值。`ros2 param set` 写错名字会直接报错，但 **yaml 里写错名字完全不报错**。
> 代码默认值比 yaml 宽松的参数（= 静默失效就等于安全余量消失）：
> `max_gimbal_torque`（0.2223 vs 0.05）、`yaw_velocity_max_out` /
> `pitch_velocity_max_out`（2.2230 vs 0.05）、`aim_max_slew_rad_s`（10.0 vs 6.0）。

> 临时验证也可以把 yaml 挂进容器（不想跑 push 时）：
> 在 `docker-compose.yml` 加一行
> `- ./sentry.yaml:/opt/sentry_ws/install/share/sentry_bringup/config/sentry.yaml`
> 然后 `docker compose restart sentry`。

---

## 8. pitch 重力前馈辨识（`pitch-id`）

pitch 上挂着炮管，**重力矩随姿态变化**。只用 P 去顶，越接近止点越容易
「攒力 → 挣脱 → 砸回」。解决办法是辨识出重力矩前馈：

```text
tau_ff(theta) = pitch_gravity_ff_cos * cos(theta) + pitch_gravity_ff_sin * sin(theta)
```

`theta` 是**控制坐标**的 pitch（`GimbalState.pitch` = `attitude.pitch - INIT 零位`）。

```powershell
# 默认：1.0 N·m 上限 / 0.02 rad/s 斜坡 / 向上走 0.40 rad
.\nuc.ps1 pitch-id

# 自定义：torque / rate / span（span 负 = 向上，正 = 向下）
.\nuc.ps1 pitch-id 1.0 0.02 -0.40 -NoRc
```

**为什么不用阶跃**：力矩阶跃在止点/静摩擦处会变成连续卡顿，测出来的是
静摩擦而不是重力矩。0.02 rad/s（≈1.1 °/s）的慢斜坡让每个角度点近似静态，
这时记录的稳态力矩才是重力矩。保护阈值（`--abort-vel` 0.30 rad/s、
`--stall-sec` 4.0 s、`--max-tracking-error` 0.30 rad、`--max-current` 28000 raw）
和要盯的输出格式见 `SAFETY_BRINGUP.md` 第 7.2 节。

辨识完把打印出来的两个系数填回 `config/sentry.yaml`：

```yaml
pitch_gravity_ff_cos: -0.0812    # N·m
pitch_gravity_ff_sin:  0.0130    # N·m
```

然后用 `.\nuc.ps1 pitch-test` 复测：`max_current` 应明显下降、`drift` 仍小。
`theta` 的方向（正 = 低头）见 `PITCH_SIGN_CALIBRATION.md`。

---

## 9. 常见问题

| 现象 | 原因 | 处理 |
|---|---|---|
| `找不到服务 .../set_parameters` | 节点名写错，或节点没起 | `ros2 node list` 确认名字 |
| 等不到 loop_response | ① 控制器没收到电机数据；② 订阅端 QoS 不是 `BEST_EFFORT`（发布端是 best_effort，RELIABLE 订阅者一条都收不到） | ① 先 `ros2 topic echo /sentry/motors`；② 见第 3 节的 QoS 契约 |
| `param set` 成功但电机没反应 | 遥控器不在对应档位 | 云台要中/上档，射击要中/上档 |
| 调完重启就回旧值 | 只改了内存 | 见第 7 节 |
| yaml 里改了但完全没效果 | 参数名拼错 / 节点名对不上 / 参数文件没加载（**不报错**） | `.\nuc.ps1 params <节点>` 复核生效值；对着 `declare_parameter` 的名字逐字比 |
| 注入信号关不掉 | 看门狗 1 秒后会兜底 | 等 1 秒；或 `ros2 topic pub --once /sentry/test/loop_signal ...` 发一条 enable=false |
| 电机抖 | kp 太大或 kd 太大 | 先降 kp，再看 |

### 应急：手动关掉注入

```bash
sentry 'ros2 topic pub --once /sentry/test/loop_signal sentry_msgs/msg/LoopSignal \
  "{loop: \"\", signal: 0.0, enable: false}"'
```

或者直接把遥控器打到底档（所有控制器都会回到安全状态）。
---

## 附：yaw 轴调试全过程（2026-09-22，实测证据链）

### 1. 先排除硬件/符号（全部实测，不要凭直觉翻符号）

| 环节 | 方法 | 结论 |
|---|---|---|
| IMU 位置（yaw 角） | 手转 yaw（`yaw_sign_probe.py`，零输出） | ✅ Δctrl_yaw = Δmotor = −0.4218 rad（1:1 同向） |
| IMU 速度（陀螺 z） | 同上，比较 d(ctrl_yaw)/dt 与 yaw_velocity | ✅ 同号 2920 / 反号 445 |
| 力矩方向 | 开环直发 `+0.3 N·m / 0.4s`（`yaw_sign_ol.py`） | ✅ dyaw=+0.2835、dmotor=+0.2984（正向） |

**结论：yaw 的符号链完全自洽 —— 任何"翻符号"的修改都是错的。**

### 2. 真正的两个根因（都是"分轴特性被忽略"）

1. **力矩变化率限制必须分轴**
   - pitch：被炮管重力压在止点上 → 需要**缓慢起步**（`max_torque_slew_nm_s: 4.0`）防"攒力-挣脱-砸回"
   - yaw：几乎**无摩擦**（0.2 N·m → 0.03s 就到 3 rad/s）→ 需要**快速刹车**（`yaw_max_torque_slew_nm_s: 20.0`）
   - 用同一个 4 N·m/s 时：从 +0.5 反到 −1.0 N·m 要 0.375 s，这期间 yaw 已冲出 1.1 rad → **必然超调/发散**
2. **yaw 静摩擦补偿**：脱开力矩实测 0.27~0.59 N·m（随角度变化，疑似线束拖拽）。
   靠 PID 攒力到脱开必然过冲 → `yaw_stiction_nm: 0.35`（卡住时补固定方向力矩，`|err|>0.01 且 |v|<0.1`）

### 3. 调参过程（`yaw_step_test.py`，step +0.2 rad）

| vel_kp | vel_kd | angle_kp | reached | max_vel | settle_err | |
|---|---|---|---|---|---|---|
| 1.482 | 7.41e-5 | 15 | −0.308 | 3.00 | 0.508 | ❌ |
| 1.482 | **0.01** | 15 | +0.2024 | 0.408 | **0.0024** | ✅ |
| 4.0 | 0.01 | 15 | −5.58 | 2.56 | 0.502 | ❌ |
| 4.0 | 0.01 | 8 | +0.496 | 1.13 | 0.296 | ❌ |
| 2.5 | 0.02 | 8 | +0.2083 | 0.324 | 0.0083 | ✅ |

**最终采用**：`yaw_velocity_kd: 0.01`（原值 7.41e-5 阻尼不足）+ `yaw_angle_max_out: 2.0`（原 8/13 = 458°/s 对无摩擦轴太激进）+ 分轴 slew + `yaw_stiction_nm: 0.35`。

### 4. 最终验证（全部通过）

| 测试 | 结果 |
|---|---|
| `yaw_step_test` 8 次重复（0.2 rad） | **8/8 reached_ok=True**，settle 0.003~0.009 rad（0.2~0.5°） |
| `yaw_step_test` 慢斜坡（0.8 rad @ 0.05 rad/s） | reached **+0.8011**（精确）、settle **0.0011 rad** |
| 手动档（假遥控器 `yaw_rc_test.py`） | 方向 ✓、速率 −0.90 vs 理论 −1.00 rad/s ✓、死区 ✓ |
| 自瞄端到端（`autoaim-test -NoRc`） | yaw err **mean 0.0184 / max 0.0363 rad**（修复前 0.19）、`autoaim_link_ok=True`、丢目标 → aim_mode=SEARCHING ✓ |

### 5. 相关参数速查

| 参数 | 值 | 作用 |
|---|---|---|
| `yaw_velocity_kd` | 0.01 | yaw 速度环阻尼（原 7.41e-5 过小） |
| `yaw_angle_max_out` | 2.0 rad/s | 角度环瞬态速度上限（原 8） |
| `yaw_max_torque_slew_nm_s` | 20.0 | yaw 力矩变化率（快速刹车） |
| `max_torque_slew_nm_s` | 4.0 | pitch 力矩变化率（缓起防卡顿） |
| `yaw_stiction_nm` | 0.35 | yaw 静摩擦补偿（0=关闭） |
| `yaw_velocity_max_out` | 1.0 N·m | yaw 力矩上限 |
