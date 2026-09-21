# 自瞄集成规格：rmcs_auto_aim_v2 ↔ 我们的 sentry-rmcs

> 来源：https://github.com/Alliance-Algorithm/rmcs_auto_aim_v2 （2026-09-21 拉取，main 分支）
> 目的：说清"把官方自瞄接到我们这套哨兵上位机"到底缺哪几块，避免重复试错。

## 一、关键事实：它**不是**普通 ROS2 节点

自瞄是 **RMCS 框架内的组件**（`package.xml` 依赖 `rmcs_executor` / `rmcs_msgs` /
`rmcs_description` / `fast_tf` / `rmcs_utility` / `hikcamera`），内部用 RMCS 的
`register_input` / `register_output` 总线通信，再由 `rmcs_executor` 的 ROS2 桥
以 `/rmcs/...` 前缀暴露成话题。

**所以它不能直接发 `sentry_msgs`**，中间必须有一层适配。

## 二、官方自瞄的接口（摘自其 README §接入自瞄）

### 输入（我们必须喂给它）
| 话题 | 类型 | 说明 |
|---|---|---|
| `/gimbal/auto_aim/camera_frame` | `rmcs_msgs::CameraFrame` | **必选**。自带曝光中点时刻的 IMU 姿态/陀螺；约定 imu_snapshot 是 **PitchLink 在 OdomImu 下的姿态**（枪口与相机刚性连接） |
| `/referee/id` | `rmcs_msgs::RobotId` | 必选，判敌我颜色（我们已有裁判系统数据） |
| `/remote/switch/right`、`/remote/switch/left`、`/remote/mouse`、`/remote/keyboard` | `rmcs_msgs::*` | 操作手输入 |

### 输出（我们要消费它）
| 话题 | 类型 | 用途 → 映射到我们这边 |
|---|---|---|
| `/auto_aim/should_control` | bool | **是否需要云台跟踪** → `GimbalCommand.tracking` |
| `/auto_aim/should_shoot` | bool | **是否可以发弹** → `GimbalCommand.fire`（我们还有 `require_tracking_to_fire` 第二道门） |
| `/auto_aim/single_shoot` | bool | 单发（能量机关） |
| `/auto_aim/control_direction` | `Eigen::Vector3d` | **目标方向向量** → 需要转成 `gimbal_yaw` / `gimbal_pitch`（弧度，**正 pitch = 低头**） |
| `/auto_aim/robot_center` | `Eigen::Vector3d` | 目标中心（可视化/前馈用） |
| `/auto_aim/ff_a` / `ff_v` | `Eigen::Vector3d` | 目标前馈角加速度/角速度（可选，用于提高跟踪） |

## 三、要补的三块

1. **RMCS 依赖链**：`rmcs_executor`、`rmcs_msgs`、`rmcs_description`、`fast_tf`、
   `rmcs_utility`、`hikcamera`（都在 Alliance-Algorithm 组织下）。装好才能编译/运行自瞄。
2. **相机通路**：`rmcs_msgs::CameraFrame` 的生产者（Hik 相机采集组件），并且要把
   **曝光时刻的 IMU 姿态**打进去 —— 这直接决定自瞄精度（我们的 IMU 在 C 板上，
   要按下面的坐标系约定喂）。
3. **适配层（我们要写的节点）**：
   - 订阅 `/rmcs/auto_aim/control_direction` + `should_control` + `should_shoot`
   - 发布 `sentry_msgs/GimbalCommand` 到 `/sentry/command`（yaw/pitch 弧度 + tracking + fire）
   - **反向**：把我们的 IMU 姿态（C 板 BMI088）转成自瞄要的 `imu_snapshot`（PitchLink@OdomImu）

## 四、坐标系约定（最高风险，必须先对齐）

我们已实测确定的约定：
- 我们的 IMU：`body_x=raw_y, body_y=-raw_x, body_z=raw_z`（= 原车 BMI088 安装矩阵）
- `pitch = asin(2(q0q2-q1q3))`，**正 pitch = 炮口向下**；`yaw` 逆时针为正
- 云台 pitch 机械行程 1.28 rad，水平位电机关 ≈2.633，限位 [-0.66, +0.24]
- 自瞄侧的 `control_direction` 是**方向向量**，`imu_snapshot` 是 **PitchLink 在 OdomImu 下的姿态**

→ 适配层必须显式做这两件事，并且**用实测验证**（不是猜）：
1. `direction → (yaw, pitch)` 的符号：建议用"万向节指向"解算，把结果与我们
   `GimbalState.pitch`（控制坐标）在同一姿态下对比，误差应 < 0.01 rad。
2. `imu_snapshot` 的轴序/手性：把我们的姿态喂过去后，让自瞄输出一个**固定**方向
   （例如正前方），看云台是否真的指向正前方。

## 五、分阶段落地（建议顺序）

| 阶段 | 内容 | 依赖 | 能验证什么 |
|---|---|---|---|
| **① 假自瞄**（不需要相机） | 写一个测试节点直接发 `/sentry/command`（`tracking=true`，yaw/pitch 以 0.2 rad/s 慢扫） | 无 | 云台 AUTO_AIM 模式、tracking 安全门、参考限速、丢目标回搜索、力矩限制 **全链路** |
| ② 真自瞄（无视觉闭环） | 装 RMCS 依赖 + 编译自瞄，适配层订阅 `control_direction` 但我们**自己喂固定方向** | RMCS 依赖 | 适配层符号正确性 |
| ③ 真自瞄（有相机） | 相机采集 + imu_snapshot 对齐 + 实车打靶 | 相机 | 端到端精度 |

## 六、进 AUTO_AIM 的硬前提（代码事实）

`gimbal_controller_node.cpp` 模式判定：
```cpp
const int sw = bench_no_rc_ ? 3 : (rc_ok ? rc_.s[0] : -1);
...
else if (sw == 1) mode = MODE_AUTO_AIM;   // SC 上档
```
- 必须 **遥控器在线** 且 **SC 拨到上档**
- `bench_no_rc=true` 会被强制当成中档（手动）→ **永远进不了自瞄**，自瞄测试不能用台架旁路
- 上游超时（`command_timeout_sec=0.3`）/ `tracking=false` / NaN / 越界 → 立刻退出跟踪进搜索

## 七、当前状态（2026-09-21）

- 我们这边：`/sentry/command` 的订阅已改 **best_effort**（对自瞄侧 RELIABLE/BEST_EFFORT 都兼容）
- 遥测：`GimbalState` 新增 `joint_yaw`/`joint_pitch`（纯编码器关节角）供底盘跟随
- 遥控器目前 **未开机**（`/sentry/remote_control` 的 `online:false`），所以自瞄模式暂时进不去

## 八、2026-09-22 修掉的致命 bug：追踪中丢靶后"大幅甩云台、彻底丢目标"

现场症状（用户原话）：**"追踪装甲板时出现了追逐、丢后大幅度转动云台，完全丢掉目标"**。
抓到的遥测特征（`docker exec sentry-rmcs tail -f /tmp/autoaim_bridge.log`）：

```
yaw: -2.7357  ref: -2.7376  aim_mode:1     ← 锁得好好的，误差 0.002 rad
yaw: +2.8588  ref: +2.8568  aim_mode:1     ← ±pi 环绕
yaw: -3.0057  ref: -3.0057  aim_mode:0     ← 掉出跟踪，进 SEARCH
yaw: +3.1149  ref: +3.1101  aim_mode:1     ← 又锁上
```

`aim_mode` 在 1↔0 之间反复跳，就是"追着追着甩出去"的直接形态。

### 根因 1（主因）：桥下发的 yaw 没做 ±pi 环绕，被云台侧安全门判为"越界脏帧"

`autoaim_bridge.py` 里的相对增量是

```python
cmd_yaw = state.yaw + wrap(yaw_world - att.yaw)
```

`state.yaw ∈ [-pi, pi]`、`wrap(...) ∈ [-pi, pi]`，两者相加**可以到 ±2pi**。
而云台侧 `TargetGate::check()` 有

```cpp
if (std::abs(raw_yaw) > p_.yaw_limit_rad)   // aim_yaw_limit_rad 默认 4.0
    return TargetVerdict::kOutOfRange;
```

于是每当云台操作点靠近 ±pi（本次实测稳定停在 -2.7 ~ -3.1），
**只要目标再偏一点，下发的 yaw 就超过 4.0 → 判越界 → 立刻掉出 TRACKING 进 SEARCH**；
下一帧角度小一点又变回 kOk → `reset_pids()` + 重新按 `aim_max_slew_rad_s` 爬过去。
来回切几十次，表现就是"追着追着大幅甩一下、彻底丢目标"。

**修复**：桥侧 `wrap_pi()` 后再下发（并加 `--yaw-limit`，默认 pi），
保证 `|cmd_yaw| <= pi < 4.0`，永远过不了越界判定。

### 根因 2：RMCS 的"无目标"报文是 **NaN 方向 + control=0**，桥必须显式翻译

实机抓到的原帧：

```
/sentry/autoaim_out = [nan, nan, nan, 0.0, 0.0]
```

桥如果按"数值非有限就整帧丢弃"，就会**一句话都不发**。
云台侧 `command_timeout_sec_ = 0.3` 一到，`age > timeout` → `kStale` → 同样进 SEARCH。
后果一样（甩/扫掠），但**从日志上完全看不出来**，排障时会被误判成"云台自己乱动"。

**修复**：新增纯函数 `classify_frame()`：

| 上游帧 | 判定 | 动作 |
|---|---|---|
| control=1 + 有效方向 | `track` | 正常跟随 |
| control=0 + 有效方向 | `search` | 算出方向但走丢帧迟滞 |
| control=0 + NaN/退化方向 | `search` | **显式**下发 `tracking=false` |
| control=1 + NaN/退化方向 | `drop` | 丢弃（绝不按 0 方向转回正前方） |
| control/shoot 非有限 | `drop` | 丢弃 |

### 根因 3：云台侧 SEARCH 中心在"上电后从未锁定过"时会停在初值 0（= 正前方）

`gimbal_controller_node.cpp` 只在 `last_verdict_ == kOk` 的那一拍才
`search_center_yaw_ = current_yaw()`。如果进入 AUTO_AIM 后**第一帧就不是 kOk**
（上电没靶、自瞄还没出目标），中心就一直是初值 `0.0`；
此时云台若停在 ±pi 附近，第一次扫掠会先甩接近 pi 的回中动作。

**修复**：新增 `search_center_set_` 标志——"每次真正进搜索只按当前位置居中一次"，
并在换档（`mode != last_mode_`）和重新跟踪（kOk）时清零。

### 顺带的健壮性修复（同样的现场）

* `--glitch-jump`（默认 1.2 rad）：持续跟踪期间单帧 yaw 跳变超阈值判为脏帧，
  **保持上一帧命令继续发**（重打时间戳，避开云台侧 0.3s 超时），
  连续超过 `--glitch-max-frames`（默认 6 ≈ 0.25s @24fps）才承认是真跳变。
* `--loss-confirm-frames`（默认 3）：单帧漏检不再立刻 `tracking=false`，
  滤掉 0/1 抖动（云台一进 SEARCH 就开始扫掠）。
* `--pitch-limit`（默认 1.30 < 云台侧 1.40）：靶子高度差大时 `elev` 会把 pitch
  推出 `aim_pitch_limit_rad`，同样触发 `kOutOfRange` 退搜索。

### 验证方式（可复现）

```bash
# 纯逻辑单测（不需要 ROS 运行时数据，25 例，含"旧公式必然越界"的回归断言）
docker run --rm -v ~/sentry-rmcs-deploy/src:/src:ro \
  -v ~/sentry-rmcs-deploy/ws_install:/opt/sentry_ws/install:ro \
  polarbear/sentry-rmcs:3.3.0b1 bash -lc \
  'source /opt/ros/jazzy/setup.bash; source /opt/sentry_ws/install/setup.bash; python3 -m pytest /src/sentry_tuner/test -q -p no:cacheprovider'
# -> 26 passed（25 个新用例 + 1 个原有 import 用例）

# 云台控制器 C++ 单测
docker run --rm -v ~/sentry-rmcs-deploy/src:/src:ro polarbear/sentry-rmcs:3.3.0b1 bash -lc \
  'mkdir -p /tmp/tws/src && cp -a /src/* /tmp/tws/src/ && cd /tmp/tws && source /opt/ros/jazzy/setup.bash && \
   colcon build --packages-select sentry_msgs sentry_control --cmake-args -DBUILD_TESTING=ON && \
   colcon test --packages-select sentry_control --event-handlers console_direct+'
# -> 11 tests from 2 test suites 全部 PASSED
```

未上电状态下的活体验证（`enable_output=false`，云台不出力）：

```
[autoaim] dir=(+nan,+nan,+nan) ctrl=0 shoot=0 act=search | att yaw=+0.068 p=+0.640
          state yaw=-0.555 p=+0.532 -> cmd yaw=-0.555 p=+0.532
          | frames=14007 glitch=0 loss_hold=0 search=14007 clamps=0 bad=0
```

即：RMCS 的 NaN 帧现在被**显式**翻译成 search，`clamps=0`（说明 wrap 后再没有越界值）。
`frames/glitch/loss_hold/search/clamps/bad` 五个计数器是排障入口：
`clamps>0` 表示曾接近越界，`bad>0` 表示上游给过锁定态脏方向。

## 九、2026-09-22 第二轮：丢靶后"跑掉"的最后一段机制（SEARCH 扫掠 + 迟滞按帧写错）

第一轮修完（§八）再上电实测，症状变成：**能锁上，但锁一下又丢、反复扫掠**。
25 秒 armed 录制里只有 28% 时间在 TRACKING、`aim_mode` 跳了 19 次。

### 抓到的三个量化事实

1. **上游丢靶是"长丢"，不是单帧抖动**：一次丢靶时长中位 **0.69s**、最长 **5.98s**
   （10 段：1.0 / 3.74 / 0.55 / 0.75 / 0.42 / 0.63 / 0.46 / 5.98 / 4.28 / 0.15 s）。
2. **SEARCH 扫掠会把相机甩出目标视野**：`search_hold_sec=1.0` 太短，
   丢靶 1 s 后就开始 ±0.9 rad、峰值 0.5 rad/s 的扫掠；
   实测一次丢靶里 `ref_yaw` 在 **2.9 s 内跑出 0.92 rad（52°）** —— 这就是用户说的
   "大幅度转动云台、完全丢掉目标"。
3. **桥的迟滞按"帧数"写是错的**：`/sentry/autoaim_out` 是 RMCS executor 心跳
   （实测 **~2000 Hz**），不是 24 fps 相机帧率。原来的"连丢 3 帧才退搜索"
   = **1.5 ms**，等于完全没有迟滞；"连续 6 帧脏帧才承认"同理（3 ms）。

### 改动

| 位置 | 原来 | 现在 | 依据 |
|---|---|---|---|
| `sentry.yaml` `search_hold_sec` | 1.0 s | **3.0 s** | 丢靶中位 0.69 s，绝大多数丢靶根本不启动扫掠 |
| `sentry.yaml` `search_range` | 0.9 rad (±52°) | **0.45 rad (±26°)** | 丢靶后应留在"最后看到目标的位置"附近 |
| `sentry.yaml` `search_velocity` | 0.5 rad/s | **0.3 rad/s** | 扫掠本身就是丢靶原因之一，越慢越容易重捕 |
| `autoaim_bridge.py` 丢帧迟滞 | 3 帧（=1.5 ms） | **`--loss-hold-sec` 0.30 s** | 按时间不是按帧数 |
| `autoaim_bridge.py` 脏帧保持 | 6 帧（=3 ms） | **`--glitch-hold-sec` 0.25 s** | 同上 |

`CommandFilter.update()` 现在接收单调时间戳，阈值全部是**秒**；
单测里专门加了一条 `test_loss_hold_covers_2khz_heartbeat_gap`
（2 kHz 心跳下必须真的扛住 0.3 s ≈ 600 帧）。

### 实测对比（同一套台架，`enable_output` 由记录器自动 arm/落闸）

| 指标 | 第一轮（修 §八 后） | 第二轮（再加 §九） |
|---|---|---|
| armed 录制时长 | 25.0 s | 30.0 s |
| TRACKING 占比 | 7.1 s / **28.3%** | 30.0 s / **100%** |
| `aim_mode` 跳变次数 | **19** | **0** |
| 跟踪误差 \|ref−yaw\| max / mean / p95 | 0.2202 / 0.0789 / 0.1715 rad | **0.0506 / 0.0062 / 0.0157 rad** |
| yaw 角速度 max / mean | 1.626 / 0.605 rad/s | **0.327 / 0.023 rad/s** |
| \|ref_yaw\| max（越界会退搜索） | 1.701 rad | 0.237 rad |
| 锁定段数 | 10 段（最长 2.34 s） | **1 段（30.01 s 连续）** |

第二轮 `aim_mode` **全程是 TRACKING、一次跳变都没有**，误差 p95 只有 0.9°，
yaw 角速度均值 0.023 rad/s —— 即"看见装甲板就一直稳稳跟住"。

> 注：第二轮用户把靶举得比第一轮稳，两台车况不完全可比；但
> "0 次跳变 / 连续 30 s 锁定 / 误差 p95 0.016 rad" 是硬指标，
> 第一轮那种反复甩出视野的现象没有再出现。

### 复现命令

```powershell
.\nuc.ps1 push                       # 重建（含新 yaml 与桥）
ssh nuc 'sed -i "s/^SENTRY_ENABLED=.*/SENTRY_ENABLED=bridge,imu,gimbal/" ~/sentry-rmcs-deploy/docker/.env;
         cd ~/sentry-rmcs-deploy/docker && docker compose up -d --force-recreate'
ssh nuc "docker exec -d sentry-rmcs bash -lc 'source /opt/sentry_ws/install/setup.bash &&
         python3 -m sentry_tuner.autoaim_bridge > /tmp/autoaim_bridge.log 2>&1'"
# 台架闭环记录（等首次锁定自动 arm，录完自动落闸）
ssh nuc "docker cp ~/sentry-rmcs-deploy/src/sentry_tuner/sentry_tuner/autoaim_live_log.py sentry-rmcs:/tmp/ &&
         docker exec -d sentry-rmcs bash -lc 'source /opt/sentry_ws/install/setup.bash &&
         python3 /tmp/autoaim_live_log.py --confirm-bench --duration 30 --max-torque 0.8 > /tmp/autoaim_live_run.log 2>&1'"
```