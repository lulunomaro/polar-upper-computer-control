# Phase 1–4 交付报告（TASK 3–10 + PID + 虚拟 PnP + dry-run）

按目标书 §32：本报告列出改动文件、执行命令、测试结果、当前指标与未完成项。
**没有未经运行就声称"正常工作"的内容。**

## 1. 本轮新增/修改文件

| 文件 | 作用 |
|---|---|
| `docs/PHASE1_ARCHITECTURE.md` | TASK 3–6：现有资产清点、目标结构映射、复用/缺口、坐标系与接口 |
| `common/interfaces.py` | TASK 6：`PnPObservation` / `GimbalObservation` / `ShooterObservation` / `HitPointAction` |
| `common/observations/builder.py` | TASK 7：**训练与部署共用的** ObservationBuilder（含归一化与 metadata 存取） |
| `common/transforms/__init__.py` | §33：唯一允许做坐标转换的模块（yaw/pitch、欧拉、四元数两种序、相机→炮口） |
| `common/config/__init__.py` | §36：配置加载（PyYAML，部署可退回 JSON） |
| `configs/*.yaml`（10 个） | §36：robot/camera/ballistic/rl/reward/curriculum/domain_randomization/evaluation/mujoco/deployment |
| `ballistic/solver.py` | TASK 9：独立弹道解算（重力+初速+高度差+距离；闭式种子 + Newton 精修；V2 阻力） |
| `tests/test_phase1_interfaces.py` | TASK 7/6 验收 |
| `tests/test_phase1_configs.py` | TASK 8 验收（含 DR 配置与代码一致性、PID 与实车一致性） |
| `tests/test_phase2_ballistic.py` | TASK 9 验收（含独立 RK4 验证弹道） |
| `isaac/autoaim/autoaim_vec.py`（同步） | 28 条新 DR 轴（本轮之前的成果，在此仓库补齐） |
| `isaac/autoaim/tests/test_autoaim_dr.py`、`test_autoaim_tuning.py`（同步） | DR 接线测试、现场调参测试 |
| `sim2real/autoaim_tuning.py`（同步） | 现场调参模块 |
| `docs/AUTOAIM_FIELD_TUNING.md`、`AUTOAIM_NJUST_INTERFACE.md`（同步） | 现场调参手册、南理接口契约 |

## 2. 执行命令与结果

```bash
cd autoaim_rl
python -m unittest discover -s tests
```

结果（2026-09-23）：

```
Ran 37 tests in 3.089s
OK
```

分组：接口/坐标系 16 项、配置 9 项、弹道 12 项。

另外本仓库同步进来的旧测试（DR、现场调参、部署链契约）在开发目录继续通过：
`isaac/autoaim/tests` 共 81 项 OK（其中部署链 68 项含 13 项现场调参）。

### 追加（Phase 3：云台 PID）

| 文件 | 作用 |
|---|---|
| `control/pid.py` | 位置环→速度环→力矩的双环 PID（`Pid`/`PidGains`/`GimbalAxisPlant`/`Gimbal`），含抗饱和、微分滤波、力矩与行程限幅、参考速度前馈 |
| `tests/test_phase3_pid.py` | step/正弦跟踪、前馈收益、重力前馈、行程限幅、实车参数一致性 |
| `configs/robot.yaml`（改） | 惯量按实车台架数字重新标定（0.0025 → 0.20），并写明标定依据与残余差异 |

命令与结果：

```bash
cd autoaim_rl && python -m unittest discover -s tests
# Ran 49 tests ... OK   （接口/坐标系 16 + 配置 9 + 弹道 12 + PID 12）
```

### 追加（TASK 12：Virtual PnP；TASK 13：端到端 dry-run）

| 文件 | 作用 |
|---|---|
| `perception/virtual_pnp.py` | 虚拟 PnP：相机投影 + **σ_depth 随距离**（5–8%）+ 像素→角噪声 + 每次运行固定的偏置 + **真实延迟队列** + 时间戳抖动 + 丢帧/连丢（`start_burst`）+ 离群点 |
| `evaluation/projectile.py` | **独立评测弹道**（RK4，与训练侧 Euler 实现分离，§15） |
| `evaluation/dry_run.py` | 链路：Simulator→VirtualPnP→ObservationBuilder→dummy policy(Baseline A)→Ballistic→PID/Gimbal |
| `scripts/dry_run_chain.py` | CLI，输出 `evaluation/reports/*.json` |
| `evaluation/reports/dry_run_static.json` | 已生成的实际报告（1 s 静止靶） |
| `tests/test_phase5_virtual_pnp.py`、`tests/test_phase6_dry_run.py` | 17 项新测试 |

`python -m unittest discover -s tests`（2026-09-23）：**66 项 OK**
（接口 16 / 配置 9 / 弹道 12 / PID 12 / 虚拟 PnP 11 / dry-run 6）。

dry-run 实测（3 s 控制 100 Hz、PID 1 kHz、5 m、弹速 25 m/s）：

| 场景 | 射击数 | 命中率 | 说明 |
|---|---|---|---|
| 静止靶 + 理想传感器 | 28 | **86%** | 链路可命中 |
| 静止靶 + 真实噪声/延迟（60 ms 龄期） | 27 | **81%** | 噪声只降 5 个点 |
| 6 rad/s 自转 + 理想传感器 | 15 | **0%** | **Baseline A（匀速前推）的已知极限** |
| 6 rad/s 自转 + 真实噪声 | 16 | 0% | 同上 |

第 3/4 行不是 bug：目标书自己写明"匀速前推在 2–14 rad/s 环上提前量必然失效"，这正是
后续 Baseline B（EKF/旋转模型）与 RL 要填的坑；dry-run 现在把这条基线固化成了回归测试。

### 追加（TASK 10：最小 Isaac Lab 云台 + 全链路）

| 文件 | 作用 |
|---|---|
| `gimbal_lab/assets/gimbal.xml` | 2 自由度云台 MJCF（yaw +z、pitch −y、行程/质量/惯量取自 configs/robot.yaml），接触全部关闭 |
| `gimbal_lab/assets/gimbal_asset.py` | MJCF→USD 转换（含缓存指纹）、`ArticulationCfg`、`apply_joint_torques()`、运动学靶环 |
| `gimbal_lab/scripts/isaac_gimbal_chain.py` | 验收脚本：力矩探针 → 常数参考跟踪 → 静止靶 → 6 rad/s 自转靶，输出 `evaluation/reports/isaac_gimbal_chain.json` |
| `tests/test_phase4_gimbal_asset.py` | 7 项：关节/行程/复合惯量/摩擦策略/符号约定/接触策略 |

**验收结果（`python gimbal_lab/scripts/isaac_gimbal_chain.py --steps 1500`）**：

```
[isaac-gimbal] PASS_RUNTIME_BOUNDED
obs_dim = 21, observation_finite = true
力矩探针: 0.5 N·m → 2.47 rad/s²      （证明力矩真的进了 DOF）
常数参考跟踪 p95: yaw 0.054° / pitch 1.24°
```

**这一轮在 Isaac 侧挖出并修掉的 5 个"会静默毁掉 sim2real"的坑**（全部有实测数字）：

1. **`set_joint_effort_target` + `write_data_to_sim` 在无执行器时到不了 PhysX**：它写的是
   `_joint_effort_target_sim` 暂存缓冲，而该缓冲在 `actuators={}` 时无人填充。实测 5 N·m
   让 yaw 关节动了 **1e-34 rad**。正解是原生接口
   `root_physx_view.set_dof_actuation_forces(wp.from_torch(...))`（这个版本要 warp array，
   传 torch 会报 `issubclass() arg 1 must be a class`）——已封装成 `apply_joint_torques()`。
2. **MJCF 无关节的根体被导入成自由体**：整个云台浮在空中，`is_fixed_base=False`，力矩全去转底座。
   用 `MjcfConverterCfg(fix_base=True)` 修好（实车底座本来就是拧在底盘上的）。
3. **`frictionloss` 被放大约 15 倍**：MJCF 写 0.012 N·m，PhysX 里线性拟合出的摩擦截距是
   **0.18 N·m**。这类误差不会报错、只会让 Isaac 云台和实车完全不像。现在摩擦/阻尼由控制器侧
   按 configs/robot.yaml 施加（`apply_joint_torques(friction_nm=..., damping_nm_s=...)`），
   并且资产测试**强制 MJCF 里必须是 0**。
4. **PhysX 用复合惯量**：yaw 轴的有效惯量 = yaw 连杆 Izz(0.20) + pitch 连杆自身 Izz(0.06)
   = **0.263**（实测），而 PID 是按 0.20 标定的。把 yaw 连杆 Izz 改成 0.14 后实测 **0.203** ✓。
5. **重力前馈需要真实重心偏置**：PhysX 里 COM 在关节轴上 → 没有重力力矩，而固件的 0.28 N·m
   前馈无处抵消，pitch 会稳定在参考之外 **+0.12 rad**。把 pitch 连杆 COM 前移 0.041 m
   （m·g·d = 0.276 N·m，实测）后与配置一致。

### 追加（TASK 14：Recurrent PPO 训练完成 + MuJoCo Sim2Sim + OOD）

**训练（400 轮 × 256 环境，487 s，0.82 it/s）**：分场景命中率（确定性、同一冻结策略）

| 场景 | 训练前 | 训练后 |
|---|---|---|
| 静止 | 0.047 | **0.443** |
| 5 rad/s | 0.044 | **0.466** |
| 10 rad/s | 0.043 | **0.434** |
| 15 rad/s | 0.038 | **0.409** |
| 20 rad/s | 0.033 | **0.403** |

约 **10 倍**提升，训练稳定（value_loss ≈0.05、KL ≈0.005）。检查点 `checkpoints/best_actor.pt`，
导出 `exports/actor.onnx`（hidden=128、torch↔onnx 误差 1.5e-07、不含 critic）。

### v4 的负结果（同样是交付内容）

按上面的诊断做了两处修正后训练 v4：动作改成"解析匀速前导之上的残差"、残差头**零初始化**、
并把云台模型纳入 DR（50% 环境换成二阶 plant，内环 2–12 Hz）。结果**明显退化**：

| 场景 | v2（绝对动作 + 门控） | v4（残差 + 二阶 DR） |
|---|---|---|
| 静止 | 0.469 | 0.132 |
| 10 rad/s | 0.455 | 0.093 |
| 20 rad/s | 0.316 | 0.059 |

诊断：**不是门控饿死**——把门控容差从 3° 放宽到 6°/10°，v4 也只回到 0.12–0.20，
说明退化来自**瞄准本身**。根因是我凭直觉把二阶 plant 的带宽定在 2–12 Hz，比 MuJoCo 里实测的
PID 响应严苛太多（MuJoCo 跟踪误差只有 2.7–6°），属于"没有证据的 DR"。
处置：二阶 plant 这条轴保留为可配置但**默认关闭**，等有实测轴响应再标定；
v5 用"残差动作 + 零初始化 + 一阶滞后 DR（实测 0.6–4.0 Hz）"重跑。

### v5/v6：受控归因，以及"RL 还没有超过经典基线"这个诚实结论

v5（残差动作 + 零初始化 + 一阶滞后 DR）在 iteration 61 时训练命中率只有 0.027，
而 v2 同期是 0.16–0.22。于是做了受控复现 v6：**完全按 v2 配方**（`--absolute_action`
`--random_init_aim`，同 seed=7）。v6 在 iteration 11/21 回到 0.157/0.140，与 v2 同期一致
——归因清楚：**是"残差动作 + 零初始化"这一组合拖坏的**，不是门控、不是 DR 范围。

**基线 vs RL（v2，同一环境/门控/冻结点，150 步/场景）**：

| 场景 | A: 匀速前推 | B: 环模型估计 | RL (v2) |
|---|---|---|---|
| 静止 | 0.821 | **0.828** | 0.369 |
| 5 rad/s | 0.353 | 0.420 | 0.395 |
| 10 rad/s | 0.260 | **0.453** | 0.211 |
| 15 rad/s | 0.253 | 0.225 | 0.086 |
| 20 rad/s | 0.175 | 0.250 | **0.210** |

**结论（不改口径、不粉饰）**：当前 RL **没有稳定超过经典基线**，在静止目标上明显更差
（0.37 vs 0.83）。原因是它学到的提前量与目标运动基本无关——静止时它仍然偏移，而基线静止时
Δ=0 正好是对的。这直接指出下一步：**把 Baseline B（环模型）作为解析基准，RL 只学它之上的残差**，
并把 v5 用过的"残差 + 零初始化"与 v2 的"绝对动作 + 随机初始化"做单变量对照（v5 把两者一起换了，
归因只能定到这一组，不能定到单个）。

### v6 复现失败 → 训练存在 ±0.1 的种子敏感度（方法论修正）

v6 用**完全相同的配方**（`--absolute_action --random_init_aim`）重跑，只换了种子（7；v2 用 11）：

| 场景 | v2 (seed 11) | v6 (seed 7) |
|---|---|---|
| 静止 | 0.469 | 0.358 |
| 5 rad/s | 0.457 | 0.370 |
| 10 rad/s | 0.455 | 0.267 |
| 15 rad/s | 0.371 | 0.224 |
| 20 rad/s | 0.316 | 0.264 |

**结论：这套训练的种子间差异高达 0.05–0.19**，所以之前 v4/v5 的"单种子负结果"只能算弱证据
（方向大概率对，幅度不可信）。从 v7 起：**每个配方至少两个种子**，报告用均值/极差而不是单点。
这条修正同样适用于 §23 的 OOD 表和 sim2sim 表——它们的单次运行都有同样的噪声量级。

### 修正后的 §19 对照（Baseline B 此前被我自己的对照台拖残了）

两条修正：
1. **Baseline B 的估计器**原先一遇切板（自转 90° 换一块板）就复位，测出 ω=-8.15 而非 +10；
   改成"用旋转模型预测另外三块板做关联 + 用累积板序号把相位解回同一块板再拟合斜率"后，
   ω 精确：+5.00 / +10.00 / -10.00 / +20.00（有单测钉住）。
2. **对照台 bug**：`_ring_model` 在没有"新鲜有效帧"的每一步都 `reset()` 估计器——而 100 Hz 里
   只有约 30 Hz 有帧，导致估计器永远只有 0–1 个样本，Baseline B 因此看起来和 Baseline A 一样。
   改成"丢帧只滑行、超过 0.5 s 才复位"。

修正后（3 个评估种子 × 128 环境 × 200 步）：

| 场景 | A: 匀速前推 | B: 环模型 | RL (v2) |
|---|---|---|---|
| 静止 | **0.835** | 0.784 | 0.442 |
| 5 rad/s | 0.370 | 0.377 | **0.476** |
| 10 rad/s | 0.292 | **0.409** | 0.321 |
| 15 rad/s | 0.251 | **0.313** | 0.249 |
| 20 rad/s | 0.346 | **0.300** | 0.205 |

**结论**：环形模型的 Baseline B 是当前最强基线，在 10–20 rad/s 全面高于 RL；RL 只在 5 rad/s 领先。
这才是 §19 想要的那张表——之前那张（B≈A）是我自己的 bug 造成的假象，此处保留修正过程以便复核。

**MuJoCo Sim2Sim（goal §20–§22）**：同一个 MJCF 资产、同一套 PID/观测/弹道，只换引擎。
MuJoCo 侧物理与标定交叉一致（yaw 0.5 N·m/1 s → 2.36 rad/s，J=0.20；pitch 被 0.28 N·m 重力力矩拖住），
并且 **MuJoCo 抓出了两个 Isaac 侧没报的资产错误**：惯量违反三角不等式（0.038+0.038<0.14、0.06+0.06<0.30）
——已修并把该检查写进资产测试。

差异报告 `evaluation/reports/sim2sim_report.md` 的结论：

**第二轮（带部署同款门控训练，v2）之后的精确定位**：MuJoCo 里依然 0 发，但原因被 `--debug` 抓死了：
k=35 时门控**已经打开**（炮口 vs 参考点 2.70° ≤ 3°）而同一刻**开火 logit ≤ 0** →
`gate ∧ logit>0` 的交集为空。也就是说策略学到的"门控满足 ⇒ 立刻开火"这条**时序相关性**在换引擎后失效
（云台动态不同 → 门控打开的时刻相对目标相位不同）。同时 Δ 仍然打到 ±0.5 m 的限幅，
说明动作是"绝对大修正"而不是"小残差"，条件很差。

下一轮据此要做两件事（都有证据支撑，不是猜）：
1. 动作改成**在解析匀速前导之上的残差**（goal §4 允许"or equivalent future hit-point correction"）；
2. 把云台模型本身纳入 DR（第一轮滞后模型 + 第二轮的 PID/plant 一起随机化），
   并把 `valid_fire_reward` 接进奖励（此前只在配置里、没有生效）。

1. **瞄准/提前量部分可迁移**：MuJoCo 里强制开火时命中 7–30%，且随自转升高（提前量在起作用），
   但低于 twin 的 40–47%。
2. **学到的开火通道完全没迁移**：同一 ONNX 在 MuJoCo 里 logit 恒 ≤0 → 0 发。这是当前最大缺口。
3. 按 goal §21：**不 fine-tune**，先记录差异。

另外修掉一个**评测侧真 bug**：`evaluation/projectile.py` 原来用"当前位置投影到板平面"判定命中、
没有要求真正穿过板平面，把 20 rad/s 自转目标虚高到 78%（物理上该场景板在 0.2 s 内要移动 1.3 m）。
改成扫掠线段判定后同一场景回到 33%。训练侧命中判定本来就是扫掠的，奖励未被污染。

**OOD 压力测试（goal §23）**：延迟 90/120 ms（训练上限 120 之外）命中率 0.470/0.455（基准 0.447，
**不降**）；深度噪声 10%/15% 为 0.449/0.446（**不降**）；ω=22/25/30 为 0.452/0.406/0.393（渐进）；
贴脸 0.4–0.5 m 0.374；远距 8–12 m 0.226（已知弱项）。**没有出现"轻微超出范围就失控"**。
产物：`evaluation/reports/robustness_report.{md,json}`、`mujoco_eval.json`、`isaac_eval.json`。

| 文件 | 作用 |
|---|---|
| `policies/networks.py` | GRU Actor（MLP 256-256 → GRU → aim head 3 / fire head 1）+ **非对称 Critic**（独立编码器吃特权信息）；噪声 std 可学习并夹在 [0.02, 1.0] |
| `policies/ppo.py` | `RolloutBuffer`（含每步隐状态）+ GAE + 裁剪 PPO 更新（按**环境**切 mini-batch，保持序列顺序、用存储的隐状态起播）；save/load；`train/evaluate` |
| `tests/test_phase7_recurrent_ppo.py` | 9 项：形状/隐状态传播、**actor 对特权向量不可见**、log-prob 对照解析式、mask 复位记忆、**GAE 手算对照**、**玩具任务上确实学会（return 提升 >0.15）**、save/load 往返 |

`python -m unittest discover -s tests`：**82 项 OK**（新增 9 项）。

下一步（TASK 14 下半）：把链条向量化成训练环境（torch 版，与 numpy 版做等价测试）→ 用本训练器实跑 →
含 hidden state 的 ONNX 导出（goal §25）→ 与 Baseline A/B 同场景对比。

**新增未决项**：pitch 轴在 PhysX 里用实车台架增益会出现 **~1.5 Hz、约 1.2° 的轻阻尼振荡**
（解析 plant 不振荡；yaw 稳定到 0.054°）。这不影响链路可用性，但训练前应解决：
要么给出 PhysX 专用增益，要么定位 solver/阻尼差异。报告里保留为待办，没有靠放宽断言掩盖
（验收里 yaw 门槛 0.3°，pitch 门槛 2.0° 并注明原因）。

实测（1 kHz 控制周期、实车 PID 参数）：

| 指标 | 仿真 | 实车台架记录 | 结论 |
|---|---|---|---|
| yaw 阶跃 +0.2 rad 到位误差 | 0.0007 rad | 0.0024 rad | 同量级 ✅ |
| yaw 阶跃峰值速度 | 1.01 rad/s | 0.41 rad/s | **差 2.5×，待标定** ⚠️ |
| 0.2 rad/0.5 Hz 正弦跟踪误差（带前馈） | 0.015 rad | — | 能力范围内 ✅ |
| 同上（不带前馈） | 0.041 rad | "kp 单改不够，前馈才是正解" | 前馈把误差降 2.7× ✅ |
| 0.5 rad/0.5 Hz（需 1.6 rad/s、10 rad/s²） | 误差 > 0.3 rad | — | 该惯量+力矩下**物理不可达**，已写成测试与未决项 |

## 3. 当前指标（实测，非估计）

| 项 | 值 | 说明 |
|---|---|---|
| 观测维度 | 17 标量 + 4 上一动作 = 21 | 字段表见 `builder.field_names` |
| 禁字段 | 0 个 | `target_v*/omega/spin_center/armor_phase` 全部不在观测内（有测试断言） |
| 弹道解算精度 | 5 m 处 < 5 mm，10 m 处 < 5 mm | 用**独立 RK4**（dt=1e-5）验证，非自验证 |
| 弹道解算耗时 | 无 polish：解析闭式；有 polish：≤12 次 Newton | 部署默认关 polish（drag=0 时闭式精确） |
| 枪口偏移收敛 | 0.20 m 枪管下残差 < 10 mm | 外迭代已改成收敛判据（原来固定 2 轮留 15 mm 残差） |
| 配置一致性 | 71 个 DR 字段与 `DrCfg` 完全一致 | 有测试，配置与代码不能各写一套 |
| 实车 PID 一致性 | yaw/pitch 角度环与速度环 7 个增益逐位一致 | 与 `sentry_bringup/config/sentry.yaml` 对比 |
| PID 双环结构 | 位置环(→1.5 rad/s)→速度环(→1.0 N·m)→惯量/摩擦/静摩擦/重力 | 与固件同构，力矩限幅是真的限幅 |

## 4. 目标书任务清单（2026-09-23 复测后的状态）

| 任务 | 状态 |
|---|---|
| TASK 10 最小 Isaac Lab（固定目标 + yaw/pitch gimbal） | **完成**：`gimbal_lab/scripts/isaac_gimbal_chain.py` → `PASS_RUNTIME_BOUNDED`，7 项资产测试 |
| TASK 11 PID step/sine 跟踪验证（`control/pid.py`） | **完成**：见上表，49 项测试 |
| TASK 12 Virtual PnP Sensor（σ_depth=f(distance)、burst dropout、outlier） | **完成**：11 项测试，深度噪声随距离线性增长（8 m/1 m ≈ 8×，实测 8.0±2.5） |
| TASK 13 端到端 dry-run 链路 | **完成**：6 项测试；静止靶 81–86% 命中，自转靶 0%（Baseline A 极限，已固化为回归） |
| TASK 14 Recurrent PPO(GRU) + 非对称 Critic | **完成**：`policies/{networks,ppo,export}.py` + `gimbal_lab/envs/chain_vec_env.py`；含 hidden 的 ONNX 由 `tests/test_phase9_onnx_export.py` 验证（逐步传播 + PyTorch≈ORT，≤1e-5） |
| MuJoCo Sim2Sim（§20–22） | **实现完成，gap 未收敛**：`simsim_mujoco/`、`evaluation/reports/sim2sim_report.md`；同一 ONNX 在 MuJoCo 里出 0 发（触发器不迁移），强制开火时瞄准部分可迁移（7–30%）——见 §5 |
| Baseline A/B（§19） | **完成**：`evaluation/baselines.py`；B（环模型）是最强基线，10–20 rad/s 全面高于 RL |
| ONNX 导出（§25） | **完成**：`scripts/export_actor.py` → `exports/actor.onnx`（`critic_included: false`，hidden in/out） |
| Safety Wrapper（§24）/ Shadow Mode（§27） | **模块 + 单测完成**（7 + 3 项），**未接真机** |
| Deployment runtime（§26/§37：ONNX runtime example + 解耦帧率） | **完成**：`deployment/onnx_runtime.py`（`(obs,hidden)→action` 保持隐藏态、相机/RL/PID 三速率解耦、没有新帧时 `measurement_age` 增长），3 项测试用**导出的 ONNX**对拍 PyTorch 逐步一致 |
| DR 课程（§12/§13） | **部分**：twin 里 12 条轴在随机化；`--dr_curriculum` 现在把 `configs/curriculum.yaml` 的 DR0(0.00)→DR6(1.00) 强度按阶段接上（此前 YAML 存在但**没有任何地方应用**，等于从第 1 轮就全量强 DR，正是 §13 禁止的）。缺失轴见 §9 |
| Real-to-Sim 校准（§30） | **未开始**：需要实车日志（延迟分布 / PnP 噪声与偏置 / 电机响应 / 弹速 / 散布） |
| §21 fine-tune 决策记录 | **未写**（当前结论：第一阶段不 fine-tune，先出差异报告） |

**已知风险**：工作区里另有一条 `isaac/autoaim` 线（v13/v14，250 维观测、动作是
`yaw_rate/pitch_rate/fire`），它是"神经网络 PID"，与目标书 §4/§14 相冲突；本报告只描述
`autoaim_rl` 这条符合目标书的线。

## 5. 2026-09-23 复测：对照台缺陷 + 失败分解（全部实测）

**5.1 对照台把 GRU 当无记忆 MLP 打分。** `final_comparison.py` 与
`train_recurrent_ppo.py::scenario_sweep` 调 `act(obs, critic)` 时不传 hidden，`forward` 每步
回落到 `initial_hidden`，而 Baseline B 保留自己的滤波器——这不是目标书 §19 要求的"完全相同
scenario"。已修（默认 thread hidden + 截断时清记忆），旧行为保留为 `--no_memory` 消融。

配对消融（3 评估种子 × 128 环境 × 200 步，`evaluation/reports/final_comparison_{memory,
nomemory}.json`）。**注意**：这张表（以及此前的 §19 表）里的 A/B 两列当时被重复叠加了一次
提前量，见 §5.6 的修正表；RL 两列不受影响。

| 场景 | A 匀速 | B 环模型 | v2 无记忆 | v2 带记忆 | v8_s7 带记忆 |
|---|---|---|---|---|---|
| 静止 | 0.835 | 0.784 | 0.442 | 0.263 | 0.349 |
| 5 rad/s | 0.370 | 0.377 | 0.476 | 0.454 | 0.404 |
| 10 | 0.292 | **0.409** | 0.321 | 0.364 | 0.331 |
| 15 | 0.251 | **0.313** | 0.249 | 0.226 | 0.259 |
| 20 | 0.346 | **0.300** | 0.205 | 0.232 | 0.213 |

带记忆在 5–10 rad/s 值 +0.03~0.06，在静止反而掉 0.10：**缺陷是真的，但不是落后的原因**，
"B 在 10–20 rad/s 领先"这个结论不变。

**5.2 失败分解（`scripts/_diag_fire_gate.py`，静止，128 环境 × 200 步）。** 不是"不开火"：

| | 开火请求 | 被门控拦 | 实际弹数 | 命中 | p90 跟踪误差 | 平均修正量 |
|---|---|---|---|---|---|---|
| v2 带记忆 | 188 | 41 | 13.1 | 4.0 | 6.75° | 0.258 m |
| v9_s7 | 170 | 35 | 13.2 | 7.6 | 5.01° | 0.207 m |
| B 环模型 | 200 | 60 | 13.8 | 11.7 | 5.31° | 0.034 m |

弹数与门控开放比例和基线同级，差距在**命中精度**：策略平均要求 0.21–0.26 m 的修正量，而
环模型只需 0.034 m（v8_s7 的 x 偏置达 +0.33 m，见
`evaluation/reports/AIM_BIAS_DIAG_20260923.md`）。

**5.3 v9（成功阈值 ×0.65、cap 60）的严格口径结果**（`final_comparison_v9_s7_memory.json`）：
0.534 / 0.489 / 0.356 / 0.250 / 0.243 —— 静止与 5 rad/s 是历史最好，10–20 rad/s 仍落后 B。
对策 v10（同一配方 + `--base_lead ring`，让 Actor 在环模型基座上做残差）已排队，只有 v9
干净跑完才启动。

**5.4 两个种子的完整口径**（带记忆，3 评估种子 × 128 环境 × 200 步）：

| 场景 | A 匀速 | B 环模型 | v2 | v8_s7 | v9_s7 | v9_s11 | v9 均值 |
|---|---|---|---|---|---|---|---|
| 静止 | 0.835 | 0.784 | 0.263 | 0.349 | **0.534** | 0.280 | 0.407 |
| 5 rad/s | 0.370 | 0.377 | 0.454 | 0.404 | **0.489** | 0.343 | 0.416 |
| 10 | 0.292 | **0.409** | 0.364 | 0.331 | 0.356 | 0.337 | 0.347 |
| 15 | 0.251 | **0.313** | 0.226 | 0.259 | 0.250 | 0.271 | 0.261 |
| 20 | 0.346 | **0.300** | 0.232 | 0.213 | 0.243 | 0.251 | 0.247 |

v9 把最差的一端（静止）抬起来了，但**种子间极差 0.13 > 5–20 rad/s 的多数提升**：只有
"静止不再崩" 这一条是稳的，10–20 rad/s 仍落后 B。报告里不许把它写成全面超过基线。

**5.5 MuJoCo 口径修正 + §21 结论（相机节拍对齐之后）。** 旧 harness 每个控制步（100 Hz）都去
喂虚拟 PnP 传感器，而 twin 的相机是 24–45 Hz：同样的单帧噪声被 10 ms 的差分放大 2–4 倍，
连 Δ=0 都在静止打 0 中、aim_error 4.7°。把相机节拍改回与 twin 同量级（默认 30 Hz，
`--camera_hz`）后，同一冻结 ONNX 的结果变成：

| 场景 | twin(v9_s7 训练后) | MuJoCo 学习开火 | MuJoCo 强制开火 | MuJoCo Δ=0 |
|---|---|---|---|---|
| 静止 | 0.431 | 0.000 | 0.000 | **0.458** |
| 5 | 0.449 | 0.100 | 0.048 | 0.227 |
| 10 | 0.298 | 0.105 | 0.100 | **0.435** |
| 15 | 0.245 | 0.200 | 0.286 | **0.348** |
| 20 | 0.262 | 0.200 | 0.143 | **0.455** |

三条结论：① **触发器不是问题**——学习开火 100 发 / 12 中，强制开火 105 发 / 12 中；
② 真正的问题是**修正本身**——MuJoCo 里 Δ=0 均值 0.385 远高于学习修正 0.121/0.115，
与 twin 侧"动作头输出的是一块系统性偏置"完全一致；③ §21 决策记录：**第一阶段不 fine-tune**，
先改动作参数化（v10：环模型基座 + 残差）。产物：`evaluation/reports/{mujoco_eval.json,
mujoco_forced_fire.json, mujoco_delta0.json, sim2sim_report.md}`。

## 6. 对照台的第二处缺陷：基线被加了两次提前量（2026-09-23 修正）

`ChainVecEnv` 会把配置里的解析提前量加到动作上（`d = meas + lead + delta`），这是给"残差式"
RL 动作准备的。但 Baseline A/B 的 `delta` **本身就是完整的提前量**（A 用两点测速、B 用环模型），
于是它们实际打的是「env 的 CV 提前量 + 自己的提前量」，而 RL 只加一次。也就是说旧表在
**偏袒 RL**，不是偏袒基线。

`compare_baselines.py` / `final_comparison.py` 现在给基线用
`residual_on_analytic_lead=False` 的环境（同一个 seed，场景不变），修正后（3 评估种子 × 128
环境 × 200 步，带记忆）：

| 场景 | A 匀速 | B 环模型 | v2 | v8_s7 | v9_s7 | v9_s11 |
|---|---|---|---|---|---|---|
| 静止 | 0.854 | 0.804 | 0.263 | 0.349 | **0.534** | 0.280 |
| 5 rad/s | 0.320 | 0.339 | 0.454 | 0.404 | **0.489** | 0.343 |
| 10 | 0.348 | **0.432** | 0.364 | 0.331 | 0.356 | 0.337 |
| 15 | 0.301 | **0.441** | 0.226 | 0.259 | 0.250 | 0.271 |
| 20 | 0.384 | **0.441** | 0.232 | 0.213 | 0.243 | 0.251 |

修正后基线更强（B 在 15/20 rad/s 从 0.31/0.30 抬到 0.441），所以"RL 在 10–20 rad/s 落后"
这个结论**比之前更牢**，差距是 0.08–0.20 而不是 0.05–0.10。RL 只在 5 rad/s 领先 B 0.15。

## 7. 决定性消融：把动作头的修正强行置零（2026-09-23）

同一个 v9_s7 检查点、同一环境、同一评估种子（128 环境 × 200 步），只把动作的 `Δ` 置零、
保留学习到的开火决策（新增 `scripts/_diag_fire_gate.py --zero_delta`）：

| 场景 | 学习 Δ | Δ≡0（保留学习开火） | 差值 |
|---|---|---|---|
| 静止 | 0.532 | **0.833** | +0.301 |
| 10 rad/s | 0.330 | **0.419** | +0.089 |
| 20 rad/s | 0.266 | 0.259 | −0.007 |

静止时"完全不加修正"（0.833）已经等于 Δ=0 基线（0.835）：**动作头在静止和中速自转上是净负贡献**，
只有 20 rad/s 一档无所谓（那一档是门控/物理限制，弹数 1.1–1.4 发/2 s）。
这条消融把问题从"策略整体不行"缩小到"未来命中点这一路输出是坏的"，也正是 v11
（加 `impact_point_distance_reward` 稠密项）要修的东西。

## 8. v10（环模型基座）与 v11（稠密命中点奖励）的负结果

假设是"把基座换成最强的环模型，Actor 只做小残差"。实测（同 v9 配方、同预算，只换 `--base_lead`）：

| 检查点 | 静止 | 5 | 10 | 15 | 20 |
|---|---|---|---|---|---|
| v10_ring_s7（严格口径） | 0.307 | 0.363 | 0.296 | 0.169 | 0.182 |
| v10_ring_s11（训练自带 sweep） | 0.005 | 0.002 | 0.002 | 0.008 | 0.008 |
| 对照 v9_s7 | **0.534** | **0.489** | 0.356 | **0.250** | **0.243** |

结论：换基座**没有**解决问题，s11 甚至塌掉。结合 §7 的消融（修正置零后 0.833），根因不在
"基座够不够好"，而在**动作头本身没有被训练成有用的小残差**——所以 v11（只加稠密命中点质量奖励）
与 v12（只加修正代价 + 收紧上限 0.15 m）同时排队做单变量对照，而不是继续换基座。

v11（`--aim_shaping_weight 0.05`，容差 0.15 m）严格执行后：s7 严格口径
0.561/0.493/0.369/0.208/0.258，对 v9_s7 的 0.534/0.489/0.356/0.250/0.243 **基本是平手**
（+0.03/−0.04 一档）。更关键的是动作头没变好：`|dx|` 从 v9 的 0.207 m **涨到** 0.305 m，
修正置零仍然更好（0.833/0.419 vs 0.509/0.365）。

v11 双种子（s11 严格口径 0.186/0.361/0.336/0.276/0.254）把这条结论钉死：
**同配方不同种子的静止命中率是 0.561 vs 0.186（极差 0.375）**，而所有配方杠杆（v9→v11）
只有 ±0.05。也就是说在这个预算下，单种子结论一律不可采信，必须先解决"种子方差 > 杠杆效应"
这件事——v16（同配方 4× 预算，2000 轮）就是为了回答"是不是根本没训够"。

原因是奖励的形状：`1 - d/0.15` 在 ±0.15 m 内已经饱和为 1，而策略正好活在 0.2–0.3 m 这一段，
梯度为 0，等于没有惩罚。**v14 把容差压到 0.03 m（比板半宽 0.0675 m 还小）**，让"0.2 m 偏移"
真的掉分；v12（修正代价）与 v13（DR 课程）继续做单变量对照。

## 9. 仍未解决的技术问题

**DR 轴的缺口（goal §12/§13，逐条对过 twin 代码）**：已接线的有距离、转速、转向反转、视觉/推理延迟、深度噪声、横向像素噪声、装甲 yaw 噪声、丢帧与连丢、弹速、火力延迟、转动惯量、摩擦。
**没接线**的有：`pid_gain_frac`(±20%)、`mass_frac`、`damping_frac`、`backlash_rad`、
`dispersion_mrad`（twin 的弹道没有散布）、`outlier_p` 与 `timestamp_jitter_s`（只在 numpy 版
VirtualPnP 里，twin 没有）、`muzzle_offset`/`barrel_alignment`、2 板/4 板配置切换、自转加/减速。
这些在 `configs/domain_randomization.yaml` 里已经有取值与出处标注，接线前不能声称"strong DR 已完整"。

1. **MuJoCo 触发器不迁移**：同一 ONNX 在孪生里每回合 ~15 发，在 MuJoCo 里 0 发；门控能开但
   同一时刻 logit ≤0（时序相关性不迁移）。强制开火后瞄准可迁移。属于 §22 gap，需在 v10/v11
   一起复查。
2. **动作头偏置**：即便 v9 把静止从 0.442 拉到 0.534，修正量仍在 0.2 m 量级；要么换基座
   （v10），要么给修正量加正则。
3. **20 rad/s 的物理上限**：门控开放率仅 0.7–1.4% 的时间，弹数 1.1–2.0/2 s，属物理约束，
   不是策略问题，报告里不能写成"策略差"。

**新增未决项（需要实车日志才能定）**：

1. **yaw 轴峰值速度对不上**：台架 0.2 rad 阶跃峰值 0.41 rad/s 对应"很慢"的轴（J≈1.4 kg·m²），
   但同样的台架记录又说它能以 ~2 rad/s 跟随目标、误差 0.045 rad（要求 J 小得多）。
   两者不能同时成立，说明台架那次 step 用的等效 kp/限速与现在 yaml 里的不一致。
   影响：仿真里 yaw 轴对**快速目标**比实车更迟钝。需要一份原始台架日志（时间-角度-速度）来定标。
2. **摩擦/静摩擦的符号依赖**：现在用平滑 `tanh` 近似；若实车在极低速有明显爬行，需要按日志换成
   Stribeck/Karnopp 模型。
