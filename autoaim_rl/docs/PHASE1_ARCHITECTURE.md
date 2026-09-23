# Phase 1：现有工程清点、目标结构映射与缺口（TASK 3–6）

依据：项目目标书（2120 行）§1/§31/§39。**本阶段不训练 PPO**，只做接口、坐标系、配置、
Ballistic Solver 与最小链路。本文是 TASK 3（架构）、TASK 4（可复用）、TASK 5（缺口）、
TASK 6（坐标系与数据接口）的交付物。

---

## 1. 现有资产清点（TASK 1–2 结果）

| 资产 | 位置 | 内容 |
|---|---|---|
| 确定性感知链（南理） | `refs/rmcs_auto_aim_v2/src/kernel/` | `detector.cpp` / `pose_estimator.cpp`(PnP) / `tracker.cpp` / `fire_control.cpp` / `transform_tree.hpp` |
| PnP 数学库 | `refs/rmcs_auto_aim_v2/src/utility/math/solve_pnp/` | `pnp_solution.cpp`、`outpost_distance_optimizer.cpp` |
| 11 状态 EKF tracker | `.../module/tracker/model/robot.hpp` | `[x,y,z,vx,vy,vz,rotation_angle,rotation_speed,radius_forward,radius_lateral,height_lateral]` |
| 南理对外接口 | `sentry-rmcs/autaim/sentry_adapter/src/sentry_adapter.cpp` | `/auto_aim/control_direction`、`/auto_aim/ff_v`、`should_control`、`should_shoot` |
| **真实云台 PID 参数** | `sentry-rmcs/ros2_ws/src/sentry_bringup/config/sentry.yaml` | 见 §4（可直接迁移进仿真，spec §7 要求优先这么做） |
| 传统自瞄桥 | `sentry-rmcs/.../sentry_tuner/autoaim_bridge.py` | `/sentry/autoaim_out` → `SentryCommand`，含前馈与迟滞 |
| 我们的 RL 环境 | `isaac/autoaim/autoaim_vec.py` | 目标运动、云台动力学、感知链、弹道、奖励、DR（28 条新轴） |
| Isaac Lab 包装 | `isaac/autoaim/autoaim_env.py` + `train_autoaim_ppo.py` | `DirectRLEnv` + rsl_rl PPO |
| 无 Isaac 训练入口 | `isaac/autoaim/autoaim_vecenv.py` + `train_autoaim_fast.py` | 秒级迭代、同一套任务核心 |
| 部署链 | `sim2real/autoaim_pipeline.py` | 相机→YOLO→PnP→跟踪→观测→策略→指令，含 `observe_positions()` 接口 |
| 现场调参 | `sim2real/autoaim_tuning.py` | 瞄点偏置/弹速/前导/门控/限幅，热加载 + 范围保护 |
| YOLO 工具与标定 | `isaac/autoaim/{probe_yolo_scene,probe_yolo_detect,calib_yolo_detector,demo_yolo_rl_chain}.py` | |
| 评测 | `isaac/autoaim/bench_autoaim_{ood,envelope,policy,limit,dr,ensemble}.py`、`eval_onnx_policy.py` | |
| NUC 上线节点 | `nuc_bringup/rl_autoaim_node.py`、`ov_ort.py` | RTSP→观测→ONNX→`/sentry/command` |

## 2. 目标结构映射（TASK 3）

```
autoaim_rl/
├── perception/      ← 复用 sim2real/autoaim_pipeline.py 的 detector/PnP 部分 + 南理接口
├── common/          ← 新建：interfaces.py、observations/builder.py、transforms/、timestamp/、config/
├── ballistic/       ← 新建：solver.py（独立于仿真弹道）+ tests
├── control/         ← 新建：gimbal_model（迁移 autoaim_vec 的动力学）+ pid（迁移 sentry.yaml 真实参数）
├── isaaclab/        ← 复用 isaac/autoaim/{autoaim_env,train_autoaim_ppo}.py（补 GRU/非对称 critic）
├── policies/        ← 新建：GRU actor-critic、wrappers、export(ONNX with hidden state)
├── mujoco/          ← 新建：云台 MJCF + 评估环境（冻结策略）
├── deployment/      ← 复用 nuc_bringup/ + sim2real/（ONNX runtime、observation_builder、safety）
├── evaluation/      ← 复用 bench_autoaim_*.py，补 scenario/metrics/reports 生成
├── configs/         ← 新建：10 个 yaml（§3）
├── scripts/         ← 新建：训练/评估/导出/dry-run 入口
├── tests/           ← 复用 isaac/autoaim/tests（81 项）
└── docs/            ← 本文件 + 验收/交付/现场调参文档
```

**迁移原则**：新目录不复制旧实现，用导入/薄包装；旧路径保持可用（spec §38：backward compatibility）。

## 3. 复用 vs 新建（TASK 4–5）

**可直接复用（不重写）**

1. 目标运动 + 感知链 + 云台动力学 + 弹道 + 奖励 + DR：`isaac/autoaim/autoaim_vec.py`
2. 真实 PID 参数：`sentry.yaml`（§4）
3. 南理 PnP/tracker/fire_control 作为确定性与接口参考
4. 部署链与现场调参、YOLO 工具、评测脚本、81 项测试

**必须新建（缺口）**

| 缺口 | 对应要求 | 优先级 |
|---|---|---|
| `PnPObservation`/`GimbalObservation`/`ShooterObservation` 统一接口 | §2 | P0 |
| **训练与部署共用的 ObservationBuilder**（含 normalization 存进 checkpoint） | §3 | P0 |
| 去掉 Actor 观测里的 `target_v*/omega/spin_center`（改由 GRU 时序估计） | §0.4/§3 | P0 |
| Ballistic Solver 独立模块 + 单测（水平/不同距离高度/弹速/极近/不可达） | §8 | P0 |
| 配置化：10 个 yaml（robot/camera/ballistic/rl/reward/curriculum/DR/eval/mujoco/deployment） | §36 | P0 |
| PID（位置环→速度环→力矩）与仿真云台一致化 | §6/§7 | P0 |
| 动作改为 future hit point(Δx,Δy,Δz) + fire | §4 | P0 |
| Virtual PnP：σ_depth=f(distance)、bias、jitter、burst dropout、outlier | §10 | P1 |
| 分阶段延迟队列（vision/inference/comm/fire） | §11 | P1 |
| 独立评测弹道实现（不得与训练同一份） | §15 | P1 |
| Recurrent PPO(GRU) + Asymmetric Actor-Critic | §4/§5/§17 | P1 |
| Curriculum：DR0–DR7 + Stage0–9，按成功率升级 | §13/§16 | P1 |
| Metrics（按目标状态分类）+ Baseline A/B | §18/§19 | P1 |
| Safety Wrapper：hit-point 限幅、参考速度/加速度限幅、fallback=保持+禁火 | §24 | P1 |
| ONNX：含 hidden state 输入输出 + 数值对齐测试 | §25 | P1 |
| MuJoCo 云台 sim2sim + gap 报告 | §20–22 | P2 |
| Shadow mode 日志 | §27 | P2 |
| 报告产物 isaac_eval.json / mujoco_eval.json / sim2sim_report.md / robustness_report.md | §37 | P2 |

---

## 4. 坐标系与数据接口（TASK 6）

### 4.1 坐标系（来源：南理 `transform_tree.hpp` + 我们的部署链）

| 坐标系 | 定义 | 原点/轴向 |
|---|---|---|
| `world` | 场地惯性系 | z 向上；目标位置/速度都在这里（南理 tracker 输出也是世界系） |
| `chassis` | 底盘 | 与 world 差一个底盘姿态（roll/pitch/yaw，IMU 提供） |
| `yaw_link` | 云台偏航 | 绕 z 旋转；`yaw` 正方向 = 向左 |
| `pitch_link` | 云台俯仰 | 绕 y 旋转；`pitch` 正方向 = 抬头 |
| `camera` | 相机 | 与 `pitch_link` 相差外参平移（南理注释：装配不引入旋转） |
| `barrel` | 炮口 | 与相机同向，相差枪口偏移（`muzzle_offset`，0.06–0.20 m 已进 DR） |
| `armor` | 装甲板 | 板面法向朝外；板心在环上，板自身可倾斜（±0.08 rad 已进 DR） |

约定：四元数/旋转矩阵/欧拉角转换**只允许**走 `common/transforms/`（本阶段建立），
禁止各文件自己写符号翻转/轴交换（§33）。已知需要转换的两处：

1. 南理 `pitch` 正方向与我们观测一致（抬头为正），但 RMCS 传统桥里 pitch 是低头为正 → 适配器必须显式取反并写测试。
2. `camera` 系（x 右、y 下、z 前）→ `bore` 系的固定旋转，已在部署链里作为 `mount_rotation` 常量（要搬进 `common/transforms/`）。

### 4.2 Actor 观测（§3，逐字段）

| 字段 | 来源 | 归一化 |
|---|---|---|
| `target_x/y/z` | PnP（南理）在 world 系位置 | 除以 10 m |
| `sin(armor_yaw)`, `cos(armor_yaw)` | PnP 姿态（`plate normal`） | 天然 [-1,1] |
| `confidence` | YOLO 置信度 | 0–1 |
| `target_valid` | 跟踪有效 | 0/1 |
| `measurement_age` | 单调时钟：now − capture_ts | 除以 0.2 s，截断 0–1 |
| `gimbal_yaw/pitch` | 云台反馈 | 弧度，除以 π |
| `gimbal_yaw_velocity/pitch_velocity` | 云台反馈 | 除以 10 rad/s |
| `imu_yaw_rate/pitch_rate` | IMU | 除以 10 rad/s |
| `bullet_speed` | 测速仪/标定值 | 除以 30 m/s |
| `estimated_fire_delay` | 标定/估计 | 除以 0.05 s |
| `dt` | 控制周期 | 除以 0.01 s |
| `previous_action` | 上一步动作（3 维 hit-point 修正） | 已归一 |

**禁止出现**：`target_vx/vy`、`target_omega`、`true_spin_center`、`true_armor_phase`
（§3 明列）——这些交给 GRU 从时序里自己估，Critic 才可以用（§5）。

### 4.3 动作（§4）

```
a = [Δx_hit, Δy_hit, Δz_hit, fire_logit]
```

`Δ*` 是**未来命中点修正量**（米，云台系），不是电机量、不是角速度。随后：

```
future_hit_point = predicted_hit_point + Δ           # RL 输出
(yaw_ref, pitch_ref, flight_time, valid) = BallisticSolver(future_hit_point, bullet_speed, extrinsics)
u = PID(yaw_ref, pitch_ref, gimbal_state)            # STM32 侧，独立存在
```

`Δ` 需要限幅（§24 Safety Layer），默认 ±0.5 m。

---

## 5. 本阶段的执行与验收顺序（TASK 7–14）

| # | 任务 | 交付 | 验收 |
|---|---|---|---|
| 7 | Observation/Action spec | `common/interfaces.py`、`common/observations/builder.py` | 单测：字段齐全、禁字段缺失、训练=部署同源、normalization 可存取 |
| 8 | configs | `configs/*.yaml`（10 个） | 单测：全部可加载、范围合法、含真实 PID 参数 |
| 9 | Ballistic Solver | `ballistic/solver.py` | 单测：水平/不同距离/不同高度/不同弹速/极近/不可达 |
| 10 | 最小 Isaac Lab | 固定目标 + yaw/pitch gimbal | 环境能 reset/step，观测维度与 §4.2 一致 |
| 11 | PID 跟踪验证 | `control/pid.py` + 台架式 step/sine 测试 | 阶跃/正弦跟踪误差达标，与 sentry.yaml 参数一致 |
| 12 | Virtual PnP Sensor | `perception/virtual_pnp.py` | σ_depth 随距离变化、bias/jitter/dropout/burst/outlier 可测 |
| 13 | 完整链路 dry-run | Simulator→VirtualPnP→Observation→dummy policy→Ballistic→PID→Gimbal | 端到端脚本跑通并输出日志 |
| 14 | Recurrent PPO | 只有 7–13 全部通过后才开始 | — |

**不做的事**：在 7–13 通过之前不再启动 PPO 训练（目标书 §39 明确）。
