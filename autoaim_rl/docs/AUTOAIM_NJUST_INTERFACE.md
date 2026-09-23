# RL 自瞄 × 南京理工 YOLO+PnP 的对接契约（2026-09-23）

> 结论：**不用让 RL 自己去估计目标**。南理的 RMCS 组件已经把「瞄准点 + 视线角速度」算好了，
> 而那正是我们网络里解析基准律（`_ResidualExport`）唯一消费的两个特征。RL 要做的是
> **消费它的输出、并对其估计误差保持鲁棒**，而不是重写一遍检测/跟踪。

## 1. 南理侧现成的输出（`sentry-rmcs/autaim/sentry_adapter/src/sentry_adapter.cpp`）

RMCS 组件注册的输入（同一进程内，由南理 `auto_aim` 组件发布）：

| RMCS 输入 | 含义 | 坐标系 |
|---|---|---|
| `/auto_aim/control_direction` | 瞄准点（含旋转模型提前量） | 世界系（需底盘姿态转换） |
| `/auto_aim/ff_v` | 视线角速度向量 = `world × world_v / d²` | 世界系, rad/s |
| `/auto_aim/should_control` | 是否锁定（`control > 0.5`） | — |
| `/auto_aim/should_shoot` | 开火请求 | — |

适配器把它们转成 ROS 话题：

| ROS 话题 | 载荷 |
|---|---|
| `/sentry/autoaim_out` | `Float64MultiArray = [dx, dy, dz, control, shoot]` |
| `/sentry/autoaim_ff_v` | `Float64MultiArray = [ff_x, ff_y, ff_z]` |

## 2. 南理 tracker 的内部状态（`rmcs_auto_aim_v2/src/module/tracker/model/robot.hpp`）

11 状态 EKF，`RobotModel::State`：

```
[x, y, z,  vx, vy, vz,  rotation_angle, rotation_speed,
 radius_forward, radius_lateral, height_lateral]
```

* `radius_forward` / `radius_lateral` 分开估计，搜索范围 **0.1–0.4 m**
* `height_lateral` 范围 **±0.2 m**（侧板可以比前后板高/低）
* `rotation_speed` 范围 **0…8π rad/s**
* `get_aimpoints()` 用上面这套环模型解出 4 块板的位置 —— 这就是 `/auto_aim/control_direction` 的来源

**这对训练的含义**：车不是正圆、侧板还有高度偏置，这些都要进 DR（已加，见 §4）。

## 3. 观测映射（RL 的 50 维单帧）

| 观测段 | 来源 | 备注 |
|---|---|---|
| 0–1 云台 yaw/pitch 反馈 | `/sentry/gimbal/state` | 与训练同一约定（pitch 抬头为正） |
| 2–3 云台角速度 | 同上 | 陀螺 |
| 4 开火冷却 | 本节点 | 0.1 s |
| 5 回合归一化时间 | 本节点 | |
| 6 `tracking` | `/auto_aim/should_control` | |
| 7..46 4 块板 × {可见, az, el, r, ṙ, aż, ėl, age, **lead_az**, **lead_el**} | az/el/r 由 `control_direction` 转到云台系；**lead_az/lead_el = 同一个瞄准点**；aż/ėl 由 `/auto_aim/ff_v` 投影得到 | 与我们的 ONNX 基准律逐字对应 |
| 47–49 上一帧动作 | 本节点 | |

**两种落地方式**

1. **今天就能用**：只用现有两个话题 → 4 个板槽只有「被南理选中的那一块」有值，
   其余为不可见。用 `--njust_single` 训练（见 §4）。
2. **信息更全（推荐）**：在 `sentry_adapter.cpp` 里把南理的 `get_aimpoints()` 的 4 个点 +
   `RobotModel::State` 一起发出来（新增一个 `Float64MultiArray`，26 个数），
   RL 就能用满 4 个板槽。这是纯 C++ 增量，不动南理的算法。

## 4. 训练侧已经就位的部分

* 观测里的「瞄准点 / 视线角速度」语义与南理一致（无需改网络与 ONNX 契约，仍是 250 维 = 5×50）。
* DR 直接按南理状态向量随机化（28 条新轴，逐条有注释和物理出处：`isaac/autoaim/autoaim_vec.py`
  的 `DrCfg`；逐条接线测试：`isaac/autoaim/tests/test_autoaim_dr.py`）：
  * 几何：`radius_forward_scale`、`radius_lateral_scale`、`height_lateral_m`、环半径、板宽高、板倾角
  * 估计误差（南理 EKF 的后验不是真值）：`est_centre_sigma_m`、`est_omega_sigma_rad_s`、
    `est_angle_sigma_rad`、`est_radius_sigma_frac`，以及重捕/切板后的
    `est_settle_s` × `est_settle_mult`（误差从数倍衰减回稳态）
  * 指令通路、外参、弹道、反馈、感知退化等见同文档 §6

## 5. 还没做的

1. `sentry_adapter.cpp` 增发 4 个瞄准点 + EKF 状态（§3 方式 2）。
2. RL 节点订阅该话题并组观测（`sim2real/autoaim_pipeline.py` 里的 `observe_positions()` 已经是
   为此准备的接口：吃「捕获时刻的 PnP/瞄准点」，自己不含检测器）。
3. 用带满 DR 的分布重训一轮，再按 §4.1.2 的同网格验收。
