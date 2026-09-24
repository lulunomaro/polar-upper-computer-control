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

## 十、2026-09-22 专项复盘：为什么"锁不准/锁不死"（5 路并行审计结论）

用户反馈："自瞄锁的不准 / 没有锁得很死的感觉 / 追踪时偶发突然转 90 度然后丢目标"。
NUC 离线，改为对已录数据（`build_artifacts/autoaim_live_*.csv`，100Hz）与上游源码
（`_refs/RMCS/rmcs_ws/src/rmcs_auto_aim_v2`、`hikcamera`）做静态复盘，分五路独立审计。

### 10.1 量化结论（21,013 个有效方向帧）

| 指标 | 数值 |
|---|---|
| 帧间方向跳变 中位 / p90 / p99 / 最大 | 0.31° / 2.32° / 17.4° / **178.6°** |
| 跳变 >15° / >30° / >90° 占比 | 1.29% / 0.28% / 0.029%（272 / 58 / 6 次） |
| >15° 事件后 1s 内丢锁 | **83.1%** |
| 6 次 >90° 事件结局 | 全部 0.30s 内丢锁、无一回到原方向 |
| 误差能量分解（方向 / 跟踪 / 交叉） | **54.5% / 32.0% / 13.5%** |
| 静止靶时方向帧间跳变 | **中位 0.0°、p99 0.1°**（round2/round6） |

→ **靶子静止时自瞄方向精度极高（0.0°）**；"锁不准"发生在**运动时**，由两块组成：
(a) 上游方向输出偶发假目标（占误差能量 54.5%，是"突然转 90 度"的唯一原因）；
(b) 云台跟随滞后（占 32%：1.8°@0.5rad/s、5.4°@1rad/s、10.6°@2rad/s，
    等效带宽 1.0~1.9Hz、等效延迟 0.06~0.09s）。

### 10.2 假目标方向的机制（源码级）

1. `component.cpp:157-173`：`dangerous_fallback: "red"` 把机器人身份**强绑成红方**
   （RMCS 注释原文："严禁比赛时启用"），使检测固定认为敌方是蓝方。
   我们当时**没接 `/referee/id`**，只能靠它跑起来。
2. `tracker.cpp:229-243`：丢靶后 **EKF 模型保留 1.5s**；重新观测时
   `tracker.cpp:350-360` 一次性 `predict(dt)`（dt 最大接近 1.5s）→ **陈旧状态复活**。
3. `robot.cpp:542-571`：检测↔模型的关联**只取最小误差、没有阈值门控**，
   且 `confidence` 完全未被使用 → 一帧误检就能把 EKF 拽到别处，输出的
   `control_direction` 随之跳到 100° 以外。
4. 结果：`control_direction` 来自 EKF 状态而非单帧检测框，所以一旦被拽走，
   会**连续多帧**输出错误方向（实测假目标持续 0.06~0.28s、最长 2.84s）。

### 10.3 本轮修复（已提交）

| 位置 | 改动 | 目的 |
|---|---|---|
| `sentry_adapter.cpp` | 新增订阅 `/sentry/referee_id` → `register_output("/referee/id")`，**只在 ID 有效时写入**（避免 ready() 提前为真而挡掉 fallback） | 把裁判系统真实敌我身份喂给自瞄 |
| `autoaim_bridge.py` | 订阅 `/sentry/referee/status` → 发布 `std_msgs/Int32 /sentry/referee_id` | 打通身份链路 |
| `sentry_autoaim_cam.yaml` | `dangerous_fallback: "red"` → `""`；`track_ids` 去掉 `OUTPOST`；`delay_ms 0→5.0` | 关掉危险开关；防单板被判成前哨站；补偿数毫秒时差 |
| `autaim/autoaim_config.yaml`（新，Dockerfile 覆盖上游） | `timeout_seconds 1.5→0.5`、`noise_vx/vy 0.2→0.05`、`noise_rotation_speed 1.0→0.2`、`min_confidence 0.5→0.65`、`score_threshold 0.7→0.85`、`image_margin 50→80` | 缩短陈旧模型窗口、抑制被单帧误检拽走、减少弱检 |
| `sentry.yaml` | `yaw_angle_kp 15→18`、`kd 0.15→0.18` | 跟随滞后降约 20%（实测误差 ∝ 目标角速度，等效 Kp 仅 5.4） |
| `autoaim_bridge.py` | 重捕保持期间 **fire 清 0**；`--reacq-*` 参数真正传入 `CommandFilter`（此前只解析未生效） | 安全性 + 参数生效 |

### 10.4 尚未做（下一步）

1. **帧-IMU 真硬件同步**（收益高、需接线）：当前 fallback 用的是"整帧到机时刻"
   与 IMU 回调到达时刻配对，不是曝光中点；误差量级 =57.3°·ω·δ（δ 数 ms，
   标称 0.3~1.7°）。要根治需把相机 Line2 接到 C 板 timer capture，
   把 `gyro_timestamp_quarter_us` 经 imu_ekf/桥透传给 `ImuSnapshot.timestamp`，
   并改 `use_hardware_sync: true`。
2. **适配器时间戳基准**：`sentry_adapter.cpp` 用 `steady_clock::now()` 强转
   `BoardClock`，与曝光信号不同源（现在 fallback 不读它所以没暴露，硬同步前必须修）。
3. **上游关联门控**（治本）：在 `robot.cpp:542-571` 增加四角重投影/马氏距离门控
   并启用 `confidence`。属于改上游代码，需在镜像里打补丁。
4. `motor_publish_rate` 250→500/1000Hz，减小 4ms 量化。
5. 前馈（`aim_ff_vel_gain`）：建议 0.4~0.8 起测，但**必须**配合
   `aim_ff_filter_sec≈0.1`（无滤波版本实测会在靶静止时把 24fps 检测抖动
   放大成云台左右摆动）；gain>1 且存在 0.06~0.12s 延迟时会反向过冲。

## 十一、2026-09-22 仿真验证：修完之后还会不会出问题？（5 路独立仿真）

针对"是否还会突然转 90 度 / 会不会锁不准"，派 5 路独立仿真（脚本与报告在 `analysis/sim/`，均可重跑）。

### 11.1 结论一句话

**还会。** 现有修复把"假的突然大角度"降下来了，但**不能根治**：
* 桥的护栏只能拦住约 **35.2%** 的假目标 episode（s3）；
* 真实数据回放（s2）：>30° 片段 166→140、>90° 片段 26→7，但**最大偏移仍有 150.2°**；
* 残余大偏移里 **2/3 是"云台物理跟不上"的累积滞后**，**1/3 是"假目标持续超过确认窗口后被放行"**。

### 11.2 各分项量化

| 分项 | 关键数字 | 判定 |
|---|---|---|
| 对象模型复现（s1） | RMS 1.70~2.53°、相关 **0.9992~0.9999** | 模型可信 |
| kp 15→18（s1） | 跟随误差只降 **14~16%**；1 Hz/2 rad/s 下 0.092 rad（目标 0.05） | **不够** |
| 加前馈 ff0.8 + 0.1s 低通（s1） | 0.0715 rad；把低通缩到 0.02s → **0.0446 rad**、超调 13.3% | 有效，但低通要短 → 更该用上游 `ff_v` |
| kp25 / kp30（s1） | 0.070 / 0.060 rad；阶跃超调 33%/44%；临界 kp≈35~51（超调 20% 的工程上限约 kp≈22） | 有收益但有振荡风险 |
| 力矩 1.0→1.5 N·m（s1） | 仅改善 **4.3%** | 不值得 |
| 假目标 episode（s3） | **172 次**（跟踪时 49.1 次/分钟）；幅度 p50/p90/p99 = 22.6°/44.7°/**170.1°**；持续 p50/p90 = 130/438 ms；82% 在 1s 内丢锁 | 主要矛盾 |
| 需把假目标压到 | **原值的 27.8%** 才能 <1 次/分钟（建议按 20~25% 设计） | 必须改上游 |
| `timeout_seconds 1.5→0.5`（s3） | 陈旧误差 >30° 降 **61.5%**、>90° 降 **71.4%** | 有效但不归零 |
| 帧-IMU 同步（s5） | δ=5ms 贡献 RMS 0.326°、max 0.796°；最多解释 17.4° 跳变的 **18.3%** | **P2，不值得优先接线** |
| 重捕状态机（s4） | 参数接线 PASS；**`hold_loss`/`hold_glitch` 仍带旧 fire（FAIL）**；确认到期时不复查是否已靠近；目标持续远离+频繁漏检时**无界保持** | 已按本轮修复 |

### 11.3 本轮按仿真结论追加的修复

| 改动 | 依据 |
|---|---|
| `hold_loss` / `hold_glitch` **fire 一律清 0** | s4 判定为安全问题（require_tracking_to_fire 门后仍可能开火） |
| 重捕保持改为**有界硬保持**：`reacq_max_hold_sec=1.0`，绝对计时**不随方向变化重置** | s4 证实的无界卡死风险；s3 的假目标持续 p90 只有 438ms，1s 保持能滤掉绝大多数 |
| `reacq_jump 0.8→1.2`、`reacq_confirm_sec 0.40→0.25` | s4：临界目标速度 = jump/confirm，1.2/0.25 → 4.8 rad/s，给 4 rad/s 目标留 20% 余量 |

### 11.4 仍然没解决、并且**必须**做的两件事

1. **上游关联门控（根治假目标）** —— s3 结论："只改配置不够，也不能保证突然转 90° 消失"。
   要在 `robot.cpp:542-571` 加：归一化重投影误差上限 + `confidence` 下限 +
   重捕需连续 2~3 帧确认；超时 stale 模型直接 erase（而不是 `predict(dt)` 后直接 `correct`）。
   桥侧护栏只能当最后一道保险。
2. **速度前馈改用上游 `ff_v`** —— s1 证明 `kp` 单改不够（1 Hz/2 rad/s 差 0.042 rad），
   前馈有效但**低通必须短**（0.02s）；而短低通又会放大视觉抖动。
   上游本来就有 `/auto_aim/ff_v`（EKF 算出的目标角速度，天然低噪低延迟）——
   把它接进来做前馈，是"既不抖又能跟上"的正解。

### 11.5 可重跑命令

```powershell
py -3 -X utf8 analysis\sim\s1_plant.py        # 对象模型 + kp/前馈/力矩 扫描
py -3 -X utf8 analysis\sim\s2_replay.py       # 真实数据回放，对比护栏开/关
py -3 -X utf8 analysis\sim\s3_false_target.py # 假目标模型 + 压制率扫描
py -3 -X utf8 analysis\sim\s4_reacq_sim.py    # 重捕状态机穷举/随机 + 安全性断言
py -3 -X utf8 analysis\sim\s5_sync.py         # 帧-IMU 同步蒙特卡洛
```

## 十二、浏览器串流播放页（含"启动自瞄"按钮）

### 12.1 地址

```
http://<NUC_IP>:18080/autoaim        # 2026-09-24 当前为 http://192.168.3.79:18080/autoaim
```

架构：`自瞄 --RTP/H.264--> mediamtx(:8889 WebRTC) --> 播放页(:18080)`。
另有 RTSP `rtsp://<ip>:8554/autoaim`、HLS `http://<ip>:8888/autoaim`、
以及 `ffmpeg -i "rtp://<ip>:5000" -c:v copy out.mp4`。

### 12.2 一次性安装

```bash
# 宿主：装 mediamtx + 播放页 + gstreamer 依赖（RMCS 官方脚本）
cd <repo>/rmcs_ws/src/rmcs_auto_aim_v2/tool && ./install-server.sh local
# 容器：装 x264 编码插件（否则日志刷 "Failed to open visualization session"）
docker exec aa_cam apt-get install -y gstreamer1.0-plugins-ugly
# 配置：visualization.framerate 必须等于 capturer.framerate（我们是 40）
```

### 12.3 启动（每次 NUC 重启后）

```bash
bash ~/sentry-rmcs-deploy/autaim/start_streamer_on_nuc.sh 192.168.3.79
```

⚠️ 为什么要跑在**容器里**：RMCS 的 `start-streamer` 用了 Python 3.9+ 语法
（`tuple[int, int]`），而 NUC 宿主机的 python3 是 3.8，直接跑会 `TypeError`。
自瞄容器是 python3.12 且 host 网络，端口直接暴露到宿主机。

### 12.4 播放页新增的"启动自瞄 / 落闸"按钮

`tool/res/playing.html` + `tool/res/start-streamer` 做了两处改动（已同步到
`sentry-rmcs/autaim/streamer/`）：

| 接口 | 作用 |
|---|---|
| `GET /api/autoaim` | 查询 `{enable_output, bench_no_rc}` |
| `POST /api/autoaim` body `1` | **启动自瞄**：`bench_no_rc=true` `bench_sw_sc=1` `require_arm_cycle=false` `enable_output=true` → 云台 INIT 回中并进入 AUTO_AIM |
| `POST /api/autoaim` body `0` | **落闸**：`enable_output=false` 并撤掉全部台架旁路 |

页面按钮行为：「启动自瞄」有二次确认（会提示云台将开始出力）；「落闸」一键执行。
页面每 5s 自动同步一次云台使能状态，按钮文字会跟着变（启动自瞄 / 自瞄已启动 / 已落闸）。

原因：遥控器没电时云台 `RC_ERR` 完全不出力，pitch 会垂到最大俯角、相机照地板；
arm 时一并打开台架旁路（`bench_no_rc` + `bench_sw_sc=1`）才能正常 hold 住。

## 十三、串流与自瞄链的开机自恢复（"串流画面必须一直开启"）

用户要求串流常开。落地成三层保障：

| 层 | 机制 | 覆盖的场景 |
|---|---|---|
| 1 | `aa_cam` 容器 `restart=unless-stopped`，且**启动命令里同时拉起串流 + executor** | NUC 重启 / 容器崩溃 → 串流自动回来 |
| 2 | `sentry-rmcs` 容器 `SENTRY_RESTART_POLICY=unless-stopped`（写进 docker/.env） | NUC 重启 → 哨兵栈自动回来（`enable_output` 默认 false，安全） |
| 3 | systemd 单元 `sentry-autoaim.service`（enabled）→ 跑 `autaim/boot_all.sh` | 拉起哨兵容器 + 等待节点就绪 + 启动 autoaim_bridge |

`aa_cam` 的启动命令（含串流的写法）：

```bash
bash -lc 'source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash \
  && (nohup python3 /opt/autoaim/bin/start-streamer /opt/autoaim > /tmp/autoaim_streamer.log 2>&1 &) \
  && sleep 2 && exec ros2 run rmcs_executor rmcs_executor --ros-args --params-file /cfg.yaml'
```

⚠️ 两个坑：
1. `/opt/autoaim`（mediamtx + 播放页）必须**烤进镜像**（本仓库用 `polarbear/rmcs-autaim:1.5`），
   否则容器重建后串流脚本就没了。
2. `boot_all.sh` 里必须**显式 `docker start aa_cam`**：`docker stop` 会把容器标记成
   "用户主动停止"，`restart=unless-stopped` 就不再自动拉起（systemd 的 `ExecStop` 正是 docker stop）。

运维命令：
```bash
sudo systemctl status sentry-autoaim     # 看状态
sudo systemctl restart sentry-autoaim    # 手动重启整条链
journalctl -u sentry-autoaim -n 50       # 看开机日志
```

## 十四、2026-09-22 实机追丢复现：TrackerV2 阈值自相矛盾（已修复）

### 14.1 现场证据

用户报告"刚刚又追丢了，而且锁不稳"后，`aa_cam` 日志连续出现：

```text
[TrackerV2]: Init OK with ENGINEER
[TrackerV2]: ENGINEER is diverged: x=0.335 y=1.997 z=-0.075 vx=1.492 vy=5.572 vz=-0.079 w=4.024
[TrackerV2]: Init OK with ENGINEER
[TrackerV2]: ENGINEER is diverged: x=0.496 y=2.024 z=0.126 vx=2.158 vy=6.867 vz=0.083 w=0.000
```

同一块装甲板的检测框一直没有消失，但模型在 0.3~0.6 s 内被删除并重新
`Init`；模型一删除，`/auto_aim/control_direction` 就暂时变 NaN，桥把它翻译成
`tracking=false`，云台立即退 SEARCH，于是表现为"追丢/锁不死"。

### 14.2 代码级根因

`RobotModel::update()` 已经把 `vx/vy` 限到 ±10 m/s：

```cpp
posterior_state[kStateVx] = std::clamp(..., -10.0, 10.0);
posterior_state[kStateVy] = std::clamp(..., -10.0, 10.0);
```

但 `RobotModel::diverged()` 却用 >5 m/s 判发散：

```cpp
std::abs(state[kStateVx]) > 5.,
std::abs(state[kStateVy]) > 5.,
```

单装甲板台架上手持/快速横移时 `vy=5~7 m/s` 是 EKF 的正常数值输出（单板
观测本身对 11 状态 RobotModel 是弱可观测量，速度会有偏高分量），不是
数值发散。旧逻辑把自己的限幅值当成假阳性源，直接删航迹。

### 14.3 修复

1. `diverged()` 的 `vx/vy` 阈值与 `update()` 的物理限幅统一为 ±10 m/s。
2. 补齐原先漏掉的 `z/vz/rotation_speed` 状态限幅；旋转速度按 ±max 对称
   限幅（配置里的 `rotation_speed_min=0` 不能直接把负角速度夹成 0）。
3. **预测步也再夹一次位置/速度**。第一轮实测 10 秒只剩一次发散，日志为
   `z=-2.050`：`update()` 后 z 已夹到 -2，但 `predict()` 又沿 vz 漂出去，
   越过 `|z|>2`。现在 `predict()` 后重新 clamp x/y/z/vx/vy/vz/w。
4. 增加 300px/角点的原始观测门控：单板错误关联若残差过大直接拒绝；
   如果一整帧所有候选都被拒绝，就用当前检测结果重新 `init`，不再让旧 EKF 接受垃圾观测。
5. 发散日志打印完整状态（x/y/z/vx/vy/vz/w），以后一次日志就能定位阈值。
6. 修复已固化为 `sentry-rmcs/autaim/patches/tracker_velocity_divergence_fix.patch`，
   并由 `docker/Dockerfile.autaim` 在构建时 `git apply`，不再依赖手工
   `docker cp` + 容器内 `colcon build`。
7. 自瞄镜像升级为 `polarbear/rmcs-autaim:1.5`。

### 14.4 仍未解决的弱观测问题

单装甲板只给 4 个角点测量，却要约束 11 状态 RobotModel，横向速度/旋转速度/
机器人几何尺寸存在结构性弱可观测。上面的修复先止血（不再误删航迹），如果
实测仍出现大 `vy` 引起的跟随抖动，下一步应做"单板降级跟踪器"
（直接跟踪装甲板中心的 az/el/az_rate/el_rate 四状态），而不是继续放宽
11 状态 EKF 的阈值。

### 14.5 台架验证（输出关闭）

- 第二轮：快速横移 10 秒，修复后的新容器 `diverged = 0`；
- 桥状态出现连续约 10 秒 `accept`，不再反复被 NaN 打断；
- 单次测试中仍有极少 `hold_loss`，属于检测器短时漏检/运动模糊的正常迟滞，
  不是航迹删除。

### 14.6 单装甲板直接跟踪（根治“框有但不锁/锁不稳”）

实测发现：`ENGINEER SMALL` 检测框置信度 0.95，但 11 状态 RobotModel 在单板下长期不收敛，
桥仍收到 NaN；继续修 EKF 只是在和“4 个测量约束 11 个状态”的结构问题对抗。

现在 `Tracker::execute()` 增加单板降级：当本帧只有一块 3D 装甲板时，直接用 PnP
板中心的 `Point3d` 构造成 `DirectArmorState` 返回，不再经过 4 装甲板 RobotModel。
这同时适用于台架单板和大角度下只能看到一块板的情况。

低力矩台架闭环结果（`max_gimbal_torque=0.5 N·m`、`yaw_velocity_max_out=0.5`）：

| 指标 | 结果 |
|---|---:|
| Yaw 误差中位 | 0.37° |
| Yaw 误差 p95 | 3.28° |
| Yaw 误差 max | 10.26° |
| Yaw 实测速度 p95 | 0.52 rad/s |
| Yaw 实测速度 max | 0.83 rad/s（上限 1.0，无过冲） |
| Pitch 误差中位 / p95 | 0.62° / 2.55° |
| 连续 `accept` 段 | 19s / 11s / 35s |

代码级回归：`autoaim_bridge_math` 单测仍通过；C++ 端 `rmcs_auto_aim_v2` 在 aa_cam
容器内以 `gcc-14` 完整编译通过。

### 14.7 大幅横移/快速换向复测与单板低通

单板直接跟踪第一版把 PnP 板中心的瞬时跳变全量喂给云台，大动作时 pitch p95 约 10.6°。
在 `DirectArmorState` 前加 50 ms 一阶低通后复测：

| 指标 | 第一版 | 加 50ms 低通 |
|---|---:|---:|
| Yaw 误差中位 / p95 | 3.17° / 10.84° | 1.47° / 6.47° |
| Pitch 误差中位 / p95 | 1.92° / 10.58° | 1.64° / 5.43° |
| Yaw 实测速度 p95 | 1.27 rad/s | 1.22 rad/s |

低通状态在 `Tracker::Impl` 内维护；超过 200 ms 的检测中断会自动重置，避免陈旧
方向在重捕时复活。测试结束云台已自动落闸。

### 14.8 相机帧率 / GPU 推理实测（2026-09-22）

现场实测：相机拉到 80 fps 后，`auto_aim_capturer` 稳定输出 80.0 FPS，但 CPU 推理
只能吃 ~32~36 FPS，说明瓶颈不在相机，而在检测器 CPU 推理。

容器本身有 Intel 核显（`/dev/dri`），OpenVINO 也装了 Intel GPU 插件，但缺少
`intel-opencl-icd`，因此 `ov.Core().available_devices` 原先只有 `CPU`。

修复：在镜像中安装 `intel-opencl-icd`，配置 `infer_device: "GPU"`，相机保持
`sentry_autoaim_cam.yaml: framerate: 80.0`。重启后实测：

```text
[auto_aim_capturer]: [FALLBACK] avg 80.0 FPS
[auto_aim]: fps: 060
```

即相机 80 fps、检测器实际 60 fps，检测吞吐相比 CPU 的 32~36 fps 提升约 70%。
对应镜像：`polarbear/rmcs-autaim:1.6`。

### 14.9 80fps/GPU 大幅横移实测结论

2026-09-22 使用 `polarbear/rmcs-autaim:1.6`（相机 80 fps、OpenVINO GPU）
做 30 秒大幅横移/快速换向测试：

| 指标 | 结果 |
|---|---:|
| 检测器实际吞吐 | 60 fps |
| Yaw 误差中位 / p95 | 2.30° / 7.64° |
| Pitch 误差中位 / p95 | 1.38° / 5.53° |
| Yaw 实测速度 p95 / max | 1.25 / 1.40 rad/s |
| 最长连续跟踪 | 16.34 s |

结论：GPU/80fps 的价值是检测更不容易漏帧、重捕更快；剩余的中心滞后主要来自视觉
参考延迟和云台闭环，而不是相机帧率。继续提高相机帧率不会消除这部分误差。

### 14.10 参考/控制延迟专项实验（2026-09-22）

在 80fps 相机 + GPU 检测器下，对比了四组参考/控制策略（同样的大幅横移动作）：

| 策略 | Yaw 中位/p95 | Pitch 中位/p95 | Yaw 实际速度 p95/max |
|---|---:|---:|---:|
| 50ms 低通，Yaw cap 1.5，前馈 0 | 2.30° / 7.64° | 1.38° / 5.53° | 1.25 / 1.40 rad/s |
| 全轴 alpha-beta + 40ms 前导 | 6.98° / 13.42° | 0.46° / 1.43° | 1.28 / 1.34 rad/s |
| X/Y 低通 + Z alpha-beta | 1.53° / 9.94° | 0.00° / 4.44° | 1.24 / 1.31 rad/s |
| Yaw 前馈 0.5 + cap 1.8 | 2.56° / 8.28° | 1.19° / 7.44° | 1.52 / 1.64 rad/s |

结论：

- 参考相位滞后约 80ms，但直接加预测/前馈会让 Yaw 相噪放大，P95 反而变差；
- 目前最稳的是 50ms 低通 + 不再前导；
- Pitch 的 alpha-beta 虽有较低 p95，但会牺牲 Yaw，因此没有全局收益；
- 最后回退到“50ms 低通 + Yaw cap 1.5 + 前馈关闭 + 默认力矩/速度刀”。
- 若下一步要继续压缩这 80ms，需要做帧-IMU 硬件时间戳对齐，而不是继续调参考滤波器。

### 14.11 帧-IMU 硬件同步代码路径（已实现，现场未接线）

2026-09-22 已把硬件同步代码路径补齐：

1. `sentry_bridge` 将 C 板 GPIO channel 6（PWM7）配置为下降沿 + 板端时间戳捕获，
   发布 `/sentry/camera_exposure_quarter_us`。
2. `imu_ekf` 用 `gyro_timestamp_quarter_us` 做积分 dt，并把同源时间戳写入
   `/sentry/attitude`。
3. `autoaim_bridge.py` 把该时间戳透传到 `/sentry/imu_raw[7]`。
4. `sentry_adapter` 把曝光时间戳和 IMU 板端时间戳同时送入 RMCS 的
   `/gimbal/auto_aim/exposure_signal` 与 `/gimbal/auto_aim/imu_snapshot`。

现场无法接线，因此 `sentry_autoaim_cam.yaml` 保持：

```yaml
use_hardware_sync: false
```

这样自瞄仍走 fallback 的 host-clock 匹配；代码和 PWM7 捕获路径已在镜像
`polarbear/rmcs-autaim:1.7` 中保留，接线后只需把该值改成 true 并重启 aa_cam。
注意：当前 BoardClock 还是直接由 32bit `timestamp_quarter_us` 构造，跨 2^32
ticks（约 1073s）需要再做 host 侧 wrap-lift，这项尚未实现。
