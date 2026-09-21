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
