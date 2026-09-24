# RL 自瞄 × 南京理工 YOLO+PnP 的对接契约（2026-09-23）

> 结论：**不用让 RL 自己去估计目标**。南理的 RMCS 组件已经把「**目标世界方向** + 视线角速度」算好了，
> 而那正是我们网络里解析基准律（`_ResidualExport`）消费的特征。**注意：方向不等于瞄准点**——
> 该话题是单位向量、**不含距离**（实测见 §1b），所以「距离」这一路要另找来源。RL 要做的是
> **消费它的输出、并对其估计误差保持鲁棒**，而不是重写一遍检测/跟踪。

## 1. 南理侧现成的输出（`sentry-rmcs/autaim/sentry_adapter/src/sentry_adapter.cpp`）

RMCS 组件注册的输入（同一进程内，由南理 `auto_aim` 组件发布）：

| RMCS 输入 | 含义 | 坐标系 |
|---|---|---|
| `/auto_aim/control_direction` | **世界系单位方向**（`|d| = 1`，已归一；**不含距离**） | 世界系（需底盘姿态转换） |
| `/auto_aim/ff_v` | 视线角速度向量 = `world × world_v / d²` | 世界系, rad/s |
| `/auto_aim/should_control` | 是否锁定（`control > 0.5`） | — |
| `/auto_aim/should_shoot` | 开火请求 | — |

## 1b 测量依据：`control_direction` 是方向，不是瞄准点（2026-09-24）

这条曾经有歧义（本文档写"瞄准点（含旋转模型提前量）"），现已实测确定：

* 归档的 `aa_trace*.csv` 与 2026-09-24 的 `export_aim.csv` 里，**每一个有限行都是单位向量**
  （`|d|` 落在 1.000±1e-3 的比例 **100%**，全量读取）；main 分支的 bridge 文档也写"自瞄给的是**世界绝对方向**"。
* 因此 `r`（距离）**不可能**来自这个话题。把它当位置用的后果已经实测过一次：`scripts/replay_real_trace.py`
  原来按"相对机器人的瞄准点"解读，等于告诉策略目标恒在 1 m 处，于是回放出来的几何完全不合理
  （"重建到枪口后方"）。该工具现在**默认拒绝**这种输入，见 `tests/test_replay_geometry.py`。
* 对本文档的落地方式意味着：**方式 1（只用现有两个话题）无法构造带 `r` 的观测**；要 `r` 就必须走方式 2，
  让适配器把 4 个点（位置）和状态一起发出来。观测表里 7..46 的 `r` 字段在方式 1 下只能留空/置零，
  并且**必须显式标注**，否则就是同一个"单位方向当距离"的错误换了个位置。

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
| 7..46 4 块板 × {可见, az, el, r, ṙ, aż, ėl, age, **lead_az**, **lead_el**} | **az/el 由 `control_direction` 转到云台系；`r` 不能**（该话题是单位方向，见下面的测量依据）；`lead_az/lead_el` 同样只是方向；aż/ėl 由 `/auto_aim/ff_v` 投影得到 | **方式 1 拿不到 `r`**，方式 2（发 `get_aimpoints()` 的 4 个点）才有 |
| 47–49 上一帧动作 | 本节点 | |

**两种落地方式**

1. **只用现有两个话题（现在就能跑，但需要一次重训）**：4 个板槽只有「被南理选中的那一块」有值，
   其余为不可见。**注意**：本文件最初写的是"用 `--njust_single` 训练，今天就能用"——**那个开关不存在**
   （全仓只有这一处提到它，代码里零处）。要真走这条路，需要先给环境加一个**单槽观测**模式
   （强制其余 3 槽 `visible=0`，因为南理话题只给一块板），再按 §4.1.2 同网格重训+验收；
   交付件（4 槽齐全训练的）**不能**直接喂这条流。
2. **信息更全（推荐；南理仓库加一处即可，2026-09-25 核对源码后修正）**：`get_aimpoints()` 在**南理的
   `rmcs_auto_aim_v2`**（另一个仓库、`main` 分支），而且它的组件**本身就是 rclcpp 节点**
   （`class AutoAimCapturerComponent final : public rmcs_executor::Component, public rclcpp::Node`），
   仓库里**已经有 ROS 发布工具**：`src/utility/rclcpp/node.details.hpp` + `posture.cpp` 里的
   `create_publisher<PoseStamped>(topic_name, qos::debug)`。所以**不需要**绕 RMCS 接口再让适配器转发
   （本文件最初写的是"在 `sentry_adapter.cpp` 里把 `get_aimpoints()` 发出来"——那个文件拿不到它，
   照那句改会白改一遍）：
   * **在拥有 tracker 的那个组件里**（就是调用 `get_aimpoints()` 的地方，`src/kernel/fire_control.cpp`），
     按上面那个工具的用法加一个 `create_publisher<std_msgs::msg::Float64MultiArray>("/auto_aim/aim_points", ...)`，
     在已经算好 `aimpoints` 的那处把 26 个数填进去发出去；
   * **不动任何算法**：那 26 个数里的 11 个 EKF 状态与 4 个瞄准点**是它本来就算出来的东西**，
     只是以前没有对外发。

   RL 侧只需要一个 ROS 话题（`nuc_bringup/rl_autoaim_node_twin.py` 已经订阅它），所以一步直发就够，
   不必引入新的 `rmcs_msgs` 类型。
   **精确布局（RL 侧按这个解析，26 个数；本文件最初只写了"26 个数"而没说清哪 26 个）**：

   | 下标 | 内容 | 数量 |
   |---|---|---|
   | 0–10 | `RobotModel::State`：`x,y,z, vx,vy,vz, rotation_angle, rotation_speed, radius_forward, radius_lateral, height_lateral` | 11 |
   | 11–22 | `get_aimpoints()` 的 4 个点，每个 `(x,y,z)`，**世界系、米**，顺序 = 南理 tracker 的槽位序 | 12 |
   | 23 | `control`（`should_control > 0.5`） | 1 |
   | 24 | `shoot`（`should_shoot`） | 1 |
   | 25 | 捕获时刻（秒，**与 `/sentry/gimbal/state` 同一时钟**，否则 `age` 无意义） | 1 |

   合计 26 = 11 + 12 + 1 + 1 + 1。**时间戳这一格是必需的**：观测里的 `age` 与延迟 DR 都建立在
   "捕获时刻"之上，用到达时刻代替会把视觉延迟算错（§3 的观测表里每一块板都有 `age` 字段）。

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

1. **南理侧**（`rmcs_auto_aim_v2`，另一个仓库）加一个 ROS publisher，把 4 个瞄准点 + EKF 状态按 26 数布局
   发到 `/auto_aim/aim_points`（§3 方式 2；用的是它**已有**的 rclcpp 发布工具，算法一行不动）。
   改的是南理仓库，需要那边同意；**我们侧不需要改动**——`nuc_bringup/rl_autoaim_node_twin.py` 已经订阅
   这个话题，字段用法已对着真实 `.msg` 核对过。
2. RL 节点订阅该话题并组观测。**2026-09-25 补**：解析/挑选那一半**已落地并测过**——
   `deployment/njust_frame.py`（26 数 → 校验 → 按**与相机模型同一条判据**挑出会被看到的那块板 →
   `PlateSample` → `PnpActorBridge` 的 21 维观测），`tests/test_njust_frame.py` 7 项，含
   "几何 → 样本 → 桥 → 契约"的端到端断言（观测里的 `sin/cos(armor_yaw)` 必须等于适配层算出的那个）。
   判据常量（`facing > 0.3`、`range ≤ 12 m`）已从 twin 里提出来共享（`common/measurement_model.py`），
   两边不会再各写一套。**2026-09-25 再补**：节点**逻辑**也已落地并测过——`deployment/autoaim_loop.py`（新鲜度门 / 速度+加速度限幅 / NaN 兜底 / halt；5 项测试含闭环"跟踪到瞄准点后开火"）。**仍缺**：①订阅那一层（rclpy 薄封装，本机无 ROS **跑不了**，但它已经写出来了：`nuc_bringup/rl_autoaim_node_twin.py`，只转发话题、不重写任何逻辑；**字段用法对着真实 `.msg` 定义逐项核对**（`sentry_msgs` 的 `SentryCommand`/`GimbalState` 就在本机），话题名全部来自 `configs/deployment.yaml`，另含 `--shadow`（只记录不下发）与 stop 文件 —— 见 `tests/test_nuc_node_contract.py` 4 项。真机上仍需一次冒烟测试）。**"要拷哪些文件"也已经有答案**：`deployment/bundle.txt` + `scripts/check_deploy_bundle.py`（遍历所有本地 import 验证清单闭合，漏一个就失败——isaac 线上次正是手动拷文件出的问题）；
   ②南理侧的 `register_output`（§5.1）。`sim2real/autoaim_pipeline.py` 的 `observe_positions()`
   是**另一条线（250 维）**的同名入口，不是这一条。
3. 用带满 DR 的分布重训一轮，再按 §4.1.2 的同网格验收。
4. **（若要走 §3 方式 1）给环境加"单槽观测"模式**：强制其余 3 槽 `visible=0`，因为南理话题只给
   被选中的那一块板。目前**没有**这个开关（`--njust_single` 从未实现），所以方式 1 今天并不"能用"，
   它同样需要一次重训。
