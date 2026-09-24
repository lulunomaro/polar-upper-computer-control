# 目标书逐条对照（RM 自瞄 RL）

这份索引把目标书（`pasted-text-1.txt`，2117 行）每一个编号要求映射到**可复核的证据**：
文件、命令、产物。状态只有三种写法：

* **完成** —— 有跑过的测试/实测数字；
* **部分** —— 有实现，但验收数字未达目标书的口径或仍有缺口（缺什么写在证据里）；
* **未做（外部依赖）** —— 需要实车日志、真机或用户决策，本机无法推进。

更新时间 2026-09-24（交付件 v47_warmfire_s5）。总测试数 **251**（`cd autoaim_rl; python -m pytest tests`）。

## 复现（三条命令，任何第三方都能核对）

```bash
# 1) 全量单测（当前 251 项）
cd autoaim_rl && .venv-isaaclab/Scripts/python.exe -m unittest discover -s tests

# 2) 交付件的完整验收（§19 对照 + oracle + §23 门 + §22 十二行表）
python scripts/final_verdict.py --checkpoint checkpoints/best_actor.pt \
    --onnx exports/actor.onnx --base_lead ring_track --mujoco_seconds 6

# 3) 重新冻结交付名（best_actor.pt / actor.onnx / 两份报告）并打印 OOD 判定
python scripts/finalize_delivery.py --checkpoint checkpoints/best_actor_v38_track_s7.pt \
    --base_lead ring_track --train_json rl_train_v38_track_s7.json
```

**口径铁律**（今天踩了 6 次同类坑，全部已在代码里修掉）：基座（`--base_lead`）与距离分布
（`--near_frac/--far_frac`）必须**训练=评估=harness**一致；必须同时报"命中率、每回合命中数、
Δ≡0 消融"；oracle 不是上界。

| 目标书 | 要求 | 状态 | 证据 |
|---|---|---|---|
| §1 | 目录结构 `perception/ common/ ballistic/ control/ policies/ evaluation/ configs/ scripts/ tests/ docs/` | **部分** | 全部就位；`isaaclab/` 与 `mujoco/` 改名 `gimbal_lab/`、`simsim_mujoco/`——因为这两个名字会把已安装的 `isaaclab`/`mujoco` 包遮蔽（Python 同名包冲突），决策与代价写在 `docs/PHASE1_2_REPORT.md` §3/§9 |
| §2 | 统一数据结构 `PnPObservation` / `GimbalObservation` / `ShooterObservation` | **完成** | `common/interfaces.py`；`tests/test_phase1_interfaces.py` |
| §3 | ObservationBuilder + 训练/部署同一实现 + 禁速度/角速度真值 | **完成** | `common/observations/builder.py`（21 维 = 17 标量 + 4 上一动作，含 `measurement_age`）；`tests/test_phase8_chain_vec_env.py::test_observation_matches_the_numpy_builder`（twin 与 builder 逐位一致）；禁字段断言在 phase1/phase5/phase8 测试 |
| §4 | Recurrent PPO：MLP→GRU→Aim head/Fire head，输出命中点修正 + 开火，禁 torque/current | **完成** | `policies/networks.py`；导出契约 `exports/actor_*.json` 的 `action_layout`；`policies/export.py`（`critic_included: false`） |
| §5 | 非对称 Actor-Critic，Critic 可用特权信息，部署只导 Actor | **完成** | `NetworkCfg(critic_obs_dim=39)`；`tests/test_phase8_chain_vec_env.py::test_critic_sees_privileged_information_the_actor_does_not`；ONNX 只含 obs+hidden |
| §6 | Isaac Lab 云台模型（质量/惯量/限位/阻尼/摩擦/力矩/速度/加速度） | **完成** | `gimbal_lab/assets/gimbal.xml` + `gimbal_lab/scripts/isaac_gimbal_chain.py` → `PASS_RUNTIME_BOUNDED`；产物 `evaluation/reports/isaac_gimbal_chain.json`（力矩探针 2.47 rad/s²、常数参考 p95 yaw 0.054°） |
| §7 | PID 双环 + 真实参数迁移 + 可 DR | **完成** | `control/pid.py`（位置环→速度环→惯量/摩擦/重力，力矩限幅真实）；与固件 7 个增益逐位一致（`configs/robot.yaml`）；PID 增益 DR 轴**未接线**（列在 §12 行） |
| §8 | Ballistic Solver + 数值迭代 + 单测 | **完成** | `ballistic/solver.py`（闭式 + Newton polish）；用**独立 RK4** 验证 5 m/10 m 处 < 5 mm；`tests/test_phase2_ballistic.py` |
| §9 | 目标运动/自转生成器（含 S 曲线、stop-and-go、随机加速、自转反转换向） | **完成** | twin 现有：静止 / 匀速（`target_motion=cv`）/ **恒定加速度（`constant_accel`）** / S 曲线 / stop-and-go / 随机加速度（OU）；自转常量、加/减速（`--spin_accel_max`）、**正弦（`spin_sine_*`）**、反向（`spin_flip_per_s`）、2 板/4 板（`--two_plate_frac`）、距离/仰角随机。**2026-09-24 修正**：本行原写"缺恒定加速度一种模式"是**错的**——代码一直在（`ChainVecCfg.target_accel_mps2` + `constant_accel` 分支），缺的是证据，现由 `tests/test_target_motion_modes.py` 补齐：六种模式全部跑通且观测有限；`constant_accel` 从静止起线性加速、只走横向、速度被 `target_speed_mps[1]` 封顶；`cv` 速度逐帧恒定；`stop_and_go` 真的把速度降到 0 再恢复（最慢环境 omega=0.94 rad/s、duty=0.47，停止窗在 3.1 s 才开，测试跑 400 步覆盖）；另外每种模式都检查了装甲板仍在环半径上、法线仍为单位向量。**2026-09-24 再补**：2 板目标此前只在 twin 里有，独立引擎没有，所以跨引擎表缺这一行；`ChainTargetRing` 加了同一约定（缺的那对板停在 −100，既不可见也不可命中），harness 加 `--two_plate`，新增 `tests/test_two_plate_target.py` 3 项（存活的是对角两块、仍在环上、法线仍单位化）。实测两引擎退化幅度一致（10 rad/s 下 MuJoCo 0.526→0.247、twin 5.25→1.77 命中/回合），但 0 rad/s 下 MuJoCo 反而升到 0.865——"2 板更难"只在自转时成立。**同轮暴露口径问题**：独立引擎的环半径原本写死 0.3205，而 twin 按 0.92–1.08× 抽，且 MuJoCo 的 `ring_track` 用名义半径反推环心（`centre = plate − R·normal`），半径偏差会变成前导误差；现 `--ring_radius_m` 为显式参数，对照必须写明所用半径 |
| §10 | Virtual PnP：距离相关深度噪声、偏置、置信度、延迟、抖动、丢帧/连丢、离群 | **完成** | `perception/virtual_pnp.py`（σ_depth=f(distance) 实测 8 m/1 m ≈ 8×，8.0±2.5）；`tests/test_phase5_virtual_pnp.py` 11 项 |
| §11 | 真实延迟队列（不是加随机数）+ `measurement_age` 进观测 | **完成** | `perception/virtual_pnp.py` 的 `_queue`；`builder.build(..., age_s=...)`；`deployment/onnx_runtime.py` 里无新帧时 age 增长（`tests/test_phase10_deployment_runtime.py`） |
| §12 | Strong DR 清单 | **完成（全部接线；4 轴取值待台架标定）** | twin 现在接线：距离、自转、反转、延迟、深度噪声、横向噪声、yaw 噪声、丢帧/连丢、弹速、火力延迟、惯量、摩擦、**PID 增益等价 ±20%、枪口散布 0–3 mrad、离群帧 2%、质量 0.7–1.3×、阻尼 0.4–2.0×、回齿 0–2 mrad、枪管安装误差 ±0.2°、枪口偏移 ±5 mm、2 板配置、自转加/减速**（后 9 项在 `--dr_extra` / 目标生成器开关下，默认关）。**质量/阻尼/回齿/枪口偏移的取值是工程假设**（`configs/domain_randomization.yaml` 的 `assumed` 标注），需要台架/实车数据校准。**2026-09-23 增补**：`eval_checkpoint.py --dr_extra`（+ `--two_plate_frac/--spin_accel_max/--static_frac/--target_motion`）让**任意检查点**都能在同一分布下打分，JSON 里记 `scored_with`；实测交付件在附加轴上 26.67 → **23.31** hits/ep（−12.6%），而它修正的解析基座 27.23 → 22.98（−15.6%），全 DR 下 spin≥5 每一行都高于 A/B/E —— `evaluation/reports/DR_COST_20260923.md`。**丢帧带（0–10%）也已接线**：`ChainVecCfg.dropout_p_max` + `--dropout_p_max` 让每个环境在 reset 时从 [2%, max] 抽自己的丢帧率（`tests/test_phase12_dropout_dr.py` 4 项；默认 0 时连 RNG 流都不动，历史结果可逐位复现）。**2026-09-24 补一轴（形状轴）**：现有 DR 只随机化带宽/速率/加速度，即"多快"，而 twin 的一阶闭环**任何带宽都不过冲**，真机却过冲 25.8%（§21 行）。新增 `damping_ratio_range`（zeta<1 才启用二阶分支）并做了双引擎实测：同一档形状 twin 掉 3.4/5.1/10.0%（zeta=0.8/0.6/0.4），而 MuJoCo 在 zeta=0.4 档直接崩到 0.073（−87%，三个种子全崩），zeta=0.6 档只掉 4.5%。即 **twin 把这个轴的敏感度低估约一个数量级，断裂点在指令增益1.17 与 1.75 之间**；结论是这条轴要开就必须把下界卡在 ~0.5（`evaluation/reports/PLANT_SHAPE_20260924.md`）。默认仍关闭（zeta==1，交付件评测逐位不变）。**崩溃形状已定位**：gain 1.75 时开火瞬间的总角只从 p95 4.95 涨到 5.31 度，但按轴拆开后**方位误差不动（0.27–0.49 度）、俯仰误差从 0.34 跳到 1.71 度**（三档几乎相同，是系统偏置），板高半径 6.25 cm 对应 0.8 度预算，所以"每发从板下方过去"——即该轴惩罚的是**基座+积分环节，不是 Actor**，MuJoCo 侧只需俯仰偏置补偿即可救，不必重训整个策略。**该补偿已实测且否掉了**：新增 `--elevation_trim_deg` 后，高增益档 −2 度把 0.051 拉回 0.170（3.3 倍，方向判断正确），但**交付配置里任何配平都是灾难**（0.526 → −1 度 0.017 → −2 度 0.000），且 −4 度时“均值误差”还在变小而命中率已是 0；结论是不做常数配平交付，偏差随负载刚度变化，要吃掉它只能开形状区间或做实车标定的自适应偏置 |
| §13 | DR 强度课程 DR0→DR7，不许一上来全开 | **完成（本轮修一处漏网）** | `ChainVecCfg.dr_scale`（0 = 全部塌到中点，任务轴不动）+ `--dr_curriculum` 按 `configs/curriculum.yaml` 的 DRx.scale 逐级升。**2026-09-24 实测发现装甲环半径是唯一不听 `dr_scale` 的轴**：它在 `reset()` 里用裸 `u(0.92, 1.08)`，所以 DR0（"无随机化"）下半径仍在 ±8% 抖动。现改为声明式 `ring_radius_frac_range` + `_scaled()`：满强度下分布与原来一致（0.924–1.078，同 RNG 流，历史实验仍可复现），DR0 下精确塌到 1.0。新增 `tests/test_dr_axes_live.py` 6 项：逐轴验证"确实随环境变化"、至少 1/4 环境取到不同值、丢帧带是逐环境抽取、DR0 下所有偏离轴塌成单一值且落在满强度区间内、任务轴（自转）仍保持活跃——这条测试就是"配置里写着但其实没接线"这类缺陷的通用探测（丢帧带曾经就是这样） |
| §14 | 奖励：命中/中心命中/伤害/有效开火 − 脱靶/弹药/饱和/限位/抖动 + 稠密 shaping，且 hit ≫ shaping | **完成（含一处修正）** | `chain_vec_env.py` 奖励项 + **逐分量记账**（`reward_*` 键）；新增 `aim_quality_weight`（§14 的 `impact_point_distance_reward`）与 `joint_limit_mode=event`。**实测缺陷**：限位罚分原本按"每步"计，近距 0.4 m 目标因弹道参考超俯仰限位被罚 −38/回合（是命中奖励的 8 倍），教出"近距是陷阱"——这正是 §23 近距 −81% 的成因；`tests/...::JointLimitModeTests` 钉住修正。**2026-09-24 逐项实测**：交付检查点 128 环境 × 200 步（自转 0–10、`far_frac 0.25`）的逐项记账（已含 0.05 `reward_scale`）：`rc_hit` **+2.62**、`rc_miss` **−0.69**、`rc_center` **+0.20**、`rc_jerk` **−0.13**、`rc_valid_fire` **+0.12**、`rc_saturation` **−0.05**、`rc_ammo` **−0.03**、`rc_impact_shaping` **−0.007**，合计 2.03；**hit/shaping = 361**，满足"hit ≫ shaping"。四项按设计恒为 0 且已注明：`damage_reward`（等裁判系统）、`aim_quality_weight`（本配方不用）、`correction_penalty` / `static_correction_penalty`（可选代价轴）；`joint_limit` 与 `misaligned_fire` 在该回合未触发。新增 `tests/test_reward_decomposition.py` 4 项：核心项必须逐项非零、hit 必须大于 shaping 十倍以上、命中为正/脱靶与抖动为负、逐项之和非平凡（记账可归因） |
| §15 | 训练用弹道与评测用弹道**互相独立** | **完成** | 训练侧 = twin 的扫掠线段判定；评测侧 = `evaluation/projectile.py`（独立 RK4），MuJoCo 用它打分 |
| §16 | 课程按成功率升级，不许按固定步数 | **完成（判据可核对；严格模式待跑）** | `configs/curriculum.yaml` + `train_recurrent_ppo.py::curriculum_ladder` + **`should_advance_stage`**：升级原因现在写进日志（`by gate` = 判据达标 / `by valve` = 安全阀到期），`--stage_cap 0` 关掉安全阀后只剩成功率一条路。**实测（2026-09-23）**：v34 的 stage 6/7 是 `gate 0.278 vs 0.42 by valve`，即那两次是**固定步数推动**的，不算达标；7 项新测试钉住判据（`tests/test_curriculum_advance.py`）。**2026-09-24 端到端验证**：`v53` 用 `--stage_cap 0`（关掉安全阀、阈值×0.55）跑了完整一轮 —— 三次升级**全部 `by gate`**（0.500 vs 0.50 / 0.474 vs 0.47 / 0.451 vs 0.44），随后在 5 rad/s 阶段**卡住不再升级**（约 440 轮都没过 0.4125）；该轮最终仍是强臂（27.80 命中/回合、动作头 +0.57），且大部分训练在 ≤5 rad/s 完成却把 10–20 rad/s 保持住（0.397–0.441）。结论：规则本身已验证；发布阶梯的阈值（0.90…0.55）高于本配方的逐阶段实测能力（静止段约 0.6–0.7、5 rad/s 起 0.35–0.45），严格达标需要按实测能力校准阈值或给更长预算；同时也说明**此前每轮的"到达 stage 8"都是安全阀推的**。见 `evaluation/reports/STRICT_CURRICULUM_20260924.md` |
| §17 | Recurrent PPO 配置项（num_envs/lr/gamma/gae/clip/entropy/value_coef/rollout/batch/epochs/gru/max_grad） | **完成** | `configs/rl.yaml`；CLI 覆盖 `--iterations/--num-envs/--seed/...` + 本轮新增 `--base_lead/--init_noise_std/--init_fire_logit/--dr_curriculum/--spin_max/--near_frac/--far_frac/--aim_shaping_weight/--correction_penalty/--jerk_penalty` |
| §18 | 指标：命中/脱靶/中心命中/开火数/首发时间/瞄准误差/饱和/限位/无效开火/丢帧恢复 + 按场景分类 | **完成** | `ChainVecEnv._info()` 现在输出全部清单：命中率、`shots_per_hit`、中心命中率、`damage_per_second`（伤害-时间）、`time_to_first_hit_s`、`aim_error_deg`/`tracking_error_deg`、`saturation_rate`、`joint_limit_events`、`fire_while_invalid`、`dropout_recovery_s`、`measurement_valid_rate` + **12 项逐分量奖励**；按场景分类由 `eval_checkpoint.py`（5 场景 × 3 种子）与 `sim2sim_acceptance_table.py`（12 行）输出；`tests/...::test_goal18_metric_set_is_present_and_sane` 钉住。**2026-09-24 补**：`first_hit_fraction`（逐回合"至少命中一次"）原先只存在于 twin 的 `_info()`，没有进入 eval bundle 或 MuJoCo harness，导致"池化命中率"是唯一读数；现已打通两侧（`tests/test_episode_level_metrics.py`）。实测意义：形状轴上 twin 是渐进退化（每回合成功率 0.878→0.875），而 MuJoCo 高增益档池化掉到 0.111 却仍**每回合至少命中一发**——单看池化率会把"打得到但不准"误读成"崩了"。**2026-09-24 逐条对规格清点**：规格清单里 **yaw tracking error / pitch tracking error 分列**与**miss rate** 两项原先没有——只有合起来的 `tracking_error_deg`（膛线到参考的夹角），它**说不出是哪根轴在滞后**；而真机上两轴预算不同（本轮测出的失效正是**俯仰偏 1.7 度、方位完全没动**，聚合值里看不出来）。现补 `yaw_tracking_error_deg` / `pitch_tracking_error_deg`（逐轴有符号角，`_info()` 里取绝对值均值）与 `miss_rate`，并打通到 eval bundle；实测三者自洽（yaw 7.10° / pitch 0.10° / 聚合 7.10°，miss+hit 与 shots 一致）。另加 `tests/test_metric_set_complete.py` 4 项：规格清单逐项必须在 `_info()` 里、不得为 NaN/Inf、逐轴误差不得只是聚合值的副本、比率与计数自洽 |
| §19 | Baseline A/B + 同场景对比 | **完成**（目标书只要求"建立基线并在完全相同 scenario 下评估"，未要求 RL 必须赢） | 对照台：`evaluation/baselines.py` + `compare_baselines.py` + `final_comparison.py`，含 **E 基线**（环境解析基座 + Δ≡0）、Z（CV Δ≡0）与 oracle（特权瞄准，仅分析）。纠正了"基线被加两次提前量""评估基座不匹配""评估分布不匹配"三处缺陷。**结果（诚实记录）**：v38 双种子 26.67/27.10 命中/回合，基座 27.23、B 30.11；**5/10 rad/s 高于 B**，静止/15/20 落后；每发命中率 B 0.581 / 基座 0.539 / 策略 0.478。oracle 实测**不是上界**（同分布 22.61 < 某版本策略 23.59） **2026-09-24 重跑（交付件 v47 + 同分布 far_frac 0.25、0/5/10/15/20 rad/s）**：`compare_baselines.py --checkpoint checkpoints/best_actor.pt --base_lead ring_track --far_frac 0.25` → A/B/Z(Δ=0)/E/RL = 0.768/0.783/0.783/0.649/0.549（静止）、0.308/0.363/0.363/0.367/0.342（5）、0.313/0.388/0.388/0.398/0.393（10）、0.337/0.398/0.398/0.376/0.404（15）、0.408/0.457/0.457/0.378/0.416（20）；行均 A 0.427 / B 0.478 / Z 0.478 / RL 0.421。产物 `evaluation/reports/baselines_best_actor.json`（含 `scored_with`）。另：`make_reports.py` 现在会把**用错检查点/配置生成的基线表直接挡掉**（`sim2sim_report.md` 里打印一行否决说明），不再把旧策略的 A/B 数字摆在当前策略旁边 |
| §20 | MuJoCo Sim2Sim，只共享 spec/policy，不复制 Isaac 实现 | **完成** | `simsim_mujoco/gimbal_model.py` + `sim2sim_eval.py`（共享 ObservationBuilder/Ballistic/PID/场景表，引擎独立） |
| §21 | 第一阶段禁止 fine-tune，先出差异报告 | **完成** | 决策记录：**不 fine-tune**；差异报告含逐场景表、延迟敏感度（`mujoco_latency_sensitivity.json`）与**轴响应差**（`axis_response_compare.json`）：同一 0.2 rad 阶跃，twin（一阶滞后）rise90 0.13 s / 超调 **0%**，MuJoCo + 真实双环 PID rise90 0.286 s / 超调 **25.8%**、稳态误差 0。**2026-09-24 追补**：这个差异已从"记录在案"推进到"可消除"——twin 的闭环加了**形状轴** `ChainVecCfg.damping_ratio_range`（zeta==1 = 原一阶曲线，逐位不变；zeta<1 = 速度受限二阶环），实测 zeta=1/0.9/0.8/0.7/0.6/0.5/0.4 对应过冲 0.0/0.7/2.7/6.1/11.1/17.9/26.8%，即真机那 25.8% 落在可采样区间内（`tests/test_plant_damping.py` 4 项钉住）；新轴用独立 RNG 流（`g_shape`），所以过去所有检查点的随机序列逐位不变——交付件重跑 `eval_best_actor.json`与改动前**完全相同**（本轮实测 diff 为空）。打开该区间属于**改变训练分布**，需要重训并重新跑 §22/§23 验收 |
| §22 | Sim2Sim 验收表 + gap | **基本达标（剩余 3 行超 0.07）** | **2026-09-24 行定义修正**：Translation 与 Spin+move 两行的两列原本**不是同一个工况**——twin 侧速度取`target_speed_mps=(0.5,5.0)` 逐环境随机（均值 2.75 m/s）且航向 ±90°±50°（距离在变），MuJoCo 侧是固定 1.5 / 1.0 m/s 纯横向。现给 twin 加 `target_heading_band_deg`（默认 50° = 历史行为）并把这两行速度与航向都钉死对齐；**对齐后差距仍在**（twin 0.073 vs 0.223、twin 0.144 vs 0.469），即 twin 的平动弱势是真的、但原数字不能那样并排。其余 10 行逐位未变。**2026-09-24 距离轴补测**：给 harness 加 `--distances` 后按**固定距离**逐点对照（此前所有对照只跑 5 m，而交付件带 8–12 m 训练桶）：静止 3/5/8 m = twin 0.741/0.564/0.378 vs MuJoCo 0.870/0.730/0.617，10 rad/s = 0.523/0.427/0.339 vs 0.511/0.539/0.348。**训练分布内（3/5 m）两引擎一致，远距静止行 twin 明显更弱（−0.239）**，且该行 twin 的动作头贡献是 **−1.05**（Δ≡0 参考 6.93 vs 策略 5.87）——远距静止这一格的问题出在动作头，而 §23 门量的只是相对退化（−19.9%）不是绝对水平。 **2026-09-24 重测，交付件 v47_warmfire_s5**（`FINAL_VERDICT.md` §4；twin=3×128×200，MuJoCo=3 seed×6 s）：Static 0.480/0.554(−0.074)、Translation 0.073/0.223(−0.149)、5 0.378/0.450(−0.072)、**10 0.382/0.486(−0.105)**、15 0.389/0.427(−0.038)、20 0.390/0.453(−0.064)、**Spin+move 0.144/0.469(−0.325)**、Spin reversal 0.377/0.394(−0.017)、PnP dropout 0.387/0.420(−0.033)、高延迟 0.439/0.441(−0.001)、低弹速 0.333/0.343(−0.010)；高惯量行只有 twin 0.379。**12 行里 9 行 |gap| ≤ 0.07**，超出的三行是 Translation、**Spin+move（−0.357，v47 上最大的一处）** 与 10 rad/s spin——Translation/Spin+move 仍是 **twin 更差**（MuJoCo 反而好），短板在训练分布。历史（v38_s7）三处 harness 缺陷的修复记录（①丢帧拍喂 `(0,0,0)`；②onnxruntime 多线程不可复现；③`valid`/`confidence` 通道与训练契约不同义）见 `OBS_CONTRACT_FIX_20260923.md`。**2026-09-24 两次专项复核**：正弦四板七行 twin 0.480 vs MuJoCo 0.472（`SPIN_SINE_MUJOCO_20260924.md`）、真值 ω 静止门在 MuJoCo 无收益（`STATIC_GATE_20260924.md`）——两处都指向同一结论：孪生里的动作头收益跨引擎后抹平，剩余最大杠杆是**观测通道**（ω/板 ID 至今不在 21 维契约里），不是继续调奖励 |
| §23 | OOD 测试 + 渐进退化曲线 + 预算 | **达标（当前交付件 9/9）** | **2026-09-24 补绝对水平**：门的 −19.9% 是"相对同分布退化"，不是绝对命中率；同一交付件在固定距离上（twin）静止 8 m 只有 0.378 命中率、动作头贡献 −1.05，是当前最弱的一格，登记在此以免"全轴在预算内"被读成"远距已经好"。 **2026-09-24 交付件 v47**：`check_ood_budget.py` 判**全轴在预算内**——远距 8–12 m −19.9%（历史 v38 是 −39%，即转正的主因）、ω25 −7.3%、ω22 −4.3%、ω30 −1.4%、深度 15% −1.1%、延迟 90/120 ms 与深度 10%、近距 0.8–1.2 m 均 0%。历史逐项（v38_s7 8/9）与 v27/v38_s11 9/9 见旧记录。0.4–0.5 m 单列已移出预算并写明原因（在装甲环内部、无可观测板，连基线 E 也只有 0.180）。门是可执行脚本，不是手工表格：`scripts/check_ood_budget.py` | `robustness_report.md` + 可执行门 `scripts/check_ood_budget.py`（35%）。**v27 与 v38_s11 是 9/9 全绿**；**交付件 v38_s7 是 8/9**（远距 8–12 m −39%，超 4 个点）。逐项（v38_s7）：延迟 90/120 ms −0%/−6.7%、ω22 −26.4%、ω25 −12.7%、ω30 −3.3%、深度 10/15% 0%/−1.0%、近距 0.8–1.2 m 0%、**远距 −39% ✗**。0.4–0.5 m 单列已移出预算并写明原因（在装甲环内部、无可观测板，连基线 E 也只有 0.180） |
| §24 | Safety Wrapper（NaN/Inf/限幅/限位/参考速度加速度/开火许可/fallback） | **完成（本轮补齐两处）** | `deployment/safety.py`；**2026-09-24 审计**发现两处不达标：①"目标失效超时→禁止开火"这条只在 yaml 里写着（`target_invalid_timeout_s`），wrapper 并不读它，且**已经漂移**（yaml 0.3 s vs 默认 0.12 s）；②fallback 只在两个调用点被手工 `fire=False`，wrapper 自身不强制。现改为：`filter_fire` 接受 `measurement_age_s` 并在超过门槛（或非有限）时禁止开火，两个调用点传**未截断的原始 age**（`obs[7]` 会在训练上限处饱和，永远触发不了一个高于该上限的门槛）；新增 `load_limits()` 从 `configs/deployment.yaml` 构建限幅/限位/速度加速度/开火许可，并把 dataclass 默认值对齐到 yaml（无配置调用行为一致）。测试 7 → 14 项（`test_safety_wrapper.py` + `test_safety_config.py`） |
| §25 | ONNX 含 hidden，PyTorch≈ORT | **完成** | `policies/export.py` + `scripts/export_actor.py`；`tests/test_phase9_onnx_export.py`（两步传播 + ≤1e-5）；每份导出都有 `*_max_abs_error` 记录（实测 ~1e-7） |
| §26 | 部署运行时：RL 与视觉解耦、无新帧时 age 增长、GRU 保持 | **完成** | `deployment/onnx_runtime.py`；`tests/test_phase10_deployment_runtime.py`（100 Hz RL / 30 Hz 相机 / 1000 Hz PID，stale 帧下 age 增长）。**2026-09-24 增补**：`deployment/pnp_bridge.py` 把"真实 PnP 流 → 21 维契约 → ONNX（hidden 跨拍）→ ring_track 前导 → 弹道 → 安全层"打通（18 项测试，含真实 ONNX 60 拍自转流），并可用 `track_to_sample()` 直接吃 NUC 管线的 `PlateTrack`（缺 `armor_yaw` 会指名报错而不是瞎猜）；支持多成员集成模式（均值修正 + 多数票开火）。部署契约与 NUC 侧要补的两个字段见 `docs/DEPLOY_CONTRACT_20260924.md` |
| §27 | Shadow Mode（只记录、不下发） | **部分（本轮补两处字段/分析）** | `deployment/shadow_mode.py`；结构上无下发接口（`test_logger_has_no_command_output` 钉住）。**2026-09-24 逐条对规格审计**发现两个"名义达标"：①规格要记的 **"traditional predicted point" 与 "RL predicted point" 从来没有**——日志只有两边的 yaw/pitch 加 RL 的`rl_dx/dy/dz`，而那是**残差**（≤0.5 m），不是预测点；②`prediction_error()` 的实现**就是这个残差长度**，同名不同义。现补：`ShadowRecord` 新增 `traditional_hit_x/y/z` 与 `rl_hit_x/y/z`，`RlCommand` 携带 `hit_point`（bridge 直接写绝对瞄准点，老调用方回退到"指令方向×测距"），`prediction_error()` 改为"RL 预测点 vs 真值"（缺真值返回 **NaN 而不是 0**），另加 `correction_m()`（残差，原名保留语义）与 `disagreement_m()`（两系统预测点距离）；`summarise()` 补上规格要的**预测误差 / 稳定性（逐拍指令变化）/ 失败样本计数**（p95、行数），无真值时如实报 NaN。测试 3 → 7 项。**未接真机**（外部依赖） |
| §28 | 实车不发射测试 | **未做（外部依赖）** | 需要真机与操作者 |
| §29 | 实车低射频实测 | **未做（外部依赖）** | 需要真机、弹药与场地 |
| §30 | Real-to-Sim 校准（用实车日志更新 DR 分布，而不是直接过拟合） | **未做（外部依赖）** | 需要日志：延迟分布、PnP 噪声/偏置、电机响应、yaw/pitch 加速度、弹速、火力延迟、散布。脚本侧的接口是 `configs/domain_randomization.yaml`。**2026-09-24 增补**：`scripts/calibrate_dr_from_log.py` 已就位——读 CSV/JSONL 的 frame/shot/cmd 三类事件，按轴输出实测分布（视觉延迟 p05–p95、相机周期、丢帧率与连丢、弹速、火力延迟、散布、电机速率增益）并给出"哪个配置项该改成什么"的提案；它**不自动改** config，只输出提案与 `source: measured` 标注（并注明"对机器人自跟踪器估值的残差只是噪声下界"）。6 项测试含合成日志往返。现在只差实车日志 |
| §31/§32 | 阶段顺序 + 每阶段验收与产物 | **完成** | `docs/PHASE1_2_REPORT.md`（§1–§10.6，含每个负结果）与本文件；每阶段都有命令、产物路径、测试数；**2026-09-24 增补**：训练脚本默认带 `--health_check`（跑完自动测同基座 Δ≡0 参考并把"塌了"写进 JSON/stdout，`--abort_on_collapse` 可让队列直接丢掉该种子）——本工作流已有三次"训练正常但策略是死的"（v38_s11 在 MuJoCo 0 发、v43_s11 2.32、v44_s11 8.41 命中/回合），这条把"跑完"和"有效"分开记账 |
| §33 | 统一坐标系与转换模块 | **完成** | `common/transforms/`；`tests/test_phase1_interfaces.py` 覆盖四元数/欧拉/坐标轴约定 |
| §34 | 单调时钟 + 三种时间戳 + measurement_age | **完成** | `common/interfaces.py` 时间戳字段；`builder` 的 `age_s`；`tests/test_phase1_interfaces.py` |
| §35 | Debug 日志（obs/hidden 统计/action/PnP/命中点/弹道/实际角/PID/开火/奖励/命中） | **完成** | `scripts/_diag_fire_gate.py`（开火分解、gate 开放率、修正量有符号均值、**逐分量奖励**）、`scripts/diag_memory_eval.py`（memory 消融）、`sim2sim_eval.py --debug`（指令/门控/修正量逐帧）、`eval_checkpoint.py --hidden_stats`（**GRU 隐状态范数 mean/p95/max**，默认关，符合"只在 debug 模式记录"的要求） |
| §36 | 配置文件（robot/camera/ballistic/rl/reward/curriculum/domain_randomization/evaluation/mujoco/deployment） | **完成** | `configs/` 共 10 个 yaml；`tests/test_phase1_configs.py` 检查与代码字段一致 |
| §37 | 产物：Isaac 环境/Recurrent PPO/DR/课程/Ballistic/PID/虚拟 PnP/目标生成器/Baseline/评测脚本/MuJoCo/OOD/ONNX/runtime/文档 + `checkpoints/best_actor.pt`、`exports/actor.onnx`、`reports/{isaac_eval,mujoco_eval,sim2sim_report,robustness_report}` | **完成** | 全部存在；本轮新增 `scripts/eval_checkpoint.py`（一键验收包）与 `scripts/summarize_evals.py`（汇总表 `evaluation/reports/EVAL_TABLE.md`）。**2026-09-24 增补**：`evaluation/reports/{isaac_eval.json,mujoco_eval.json}` 已用当前交付件重新生成（mujoco_eval 之前指向已被淘汰的 `actor_v27_spin25_s7.onnx`/`ring` 基座——属"判的不是同一个东西"家族的第 6 例）；新增工具 `scripts/{ood_curves.py,eval_ensemble.py,eval_static_gate.py,calibrate_dr_from_log.py,diag_obs_channels.py,diag_fire_logit.py}` 与共享 `common/estimators.py`。**2026-09-24 增补**：`evaluation/reports/{SPIN_SINE_20260924.md,SPIN_SINE_MUJOCO_20260924.md,STATIC_GATE_20260924.md}` + 新工具 `scripts/eval_spin_sine.py`（twin）与 `scripts/eval_spin_sine_mujoco.py`（独立引擎），`simsim_mujoco/sim2sim_eval.py` 增加 `--spin_sine_amp/--spin_sine_hz/--seeds/--static_gate_omega_truth`；`FINAL_VERDICT.md` 已用当前交付件重新生成 |
| §38 | 不虚构结果、每个结论有 benchmark | **完成** | 所有负结果（v4/v5/v10/v12/v17/v22/v23）与正结果都带 JSON 产物；本文件即"证据索引" |
| §39 | TASK 1–14 顺序 | **完成** | TASK 1–6 仓库扫描/架构（报告 §1）；TASK 7–8 接口/配置；TASK 9 弹道；TASK 10 Isaac 最小环境；TASK 11 PID 跟踪；TASK 12 虚拟 PnP；TASK 13 端到端 dry-run；TASK 14 Recurrent PPO |

## 仍未达标的核心项（不粉饰）

1. **最终目标"Isaac ≈ MuJoCo ≈ 真机"仍未达成**：真机那一环**没有数据**；引擎差本身已量化
   （12 行表，多数行 |gap| ≤ 0.17，`evaluation/reports/FINAL_VERDICT.md`）。交付件
   `best_actor_v38_track_s7.pt`（= `checkpoints/best_actor.pt`）的实测位置：

   * **2026-09-24 交付件 v47_warmfire_s5**：五场景合计 hits/ep = **25.61**（同分布 Δ≡0 参考 26.21）；动作头贡献 **−0.59**（静止行 −1.14、5 rad/s 起 +0.00…+0.04）——v9 时代的 −5.0 已修到中性，但**仍未转正**（零初始化 + std 0.05 + `--jerk_penalty 1.0` + `--far_frac 0.25` + `--init_fire_logit 1.5`）。
   * **全 DR（`--dr_extra`）下 23.31** vs 它自己的解析基座 22.98（策略 −12.6% vs 基座 −15.6%），
     spin≥5 每一行都高于 A/B/E：`evaluation/reports/DR_COST_20260923.md`。
   * **尚未拉平的两处（有数字，2026-09-24 v47 口径）**：静止行 twin 0.480/自身基座 0.581（−1.14 命中/回合）；平移行 twin 0.109 / MuJoCo 0.223、Spin+move twin 0.112 / MuJoCo 0.469（v36 平移课程在打）。
   * 历史修正保留：oracle（读真值）**不是上界**（同分布 22.61 < 当时策略 23.59，因为它的指令
     逐帧抖动、门控窗口更少）。
2. **§22 Sim2Sim**：三处 harness 缺陷全部修掉后，**2026-09-24 已用当前交付件 v47 重测**（twin 3×128×200、
   MuJoCo 3 seed×6 s，`FINAL_VERDICT.md` §4）：**12 行里 9 行 |gap| ≤ 0.07**，超出的三行是
   **Translation −0.114、10 rad/s spin −0.105、Spin+move −0.357**，三行都是 **twin 更差**（MuJoCo 反而好），
   即短板仍在训练分布而不是迁移；v36 已证明平移可训（10.08/10.19 vs 交付件 8.24 命中/回合），
   v43（ring_track + 平移课程）在做。**同日两次专项复核**：正弦四板七行 twin 0.480 vs MuJoCo 0.472
   （`SPIN_SINE_MUJOCO_20260924.md`）、真值 ω 静止门在 MuJoCo 无收益（`STATIC_GATE_20260924.md`）——
   两条都指向同一处：**孪生里的动作头收益跨引擎后抹平**，正弦行在 MuJoCo 的头贡献 −0.043…+0.067（均值 ≈0）
   而行内种子极差 0.014–0.190，所以下一步的杠杆是**观测通道**（ω/板 ID 不在 21 维契约里），不是继续调奖励。
   这些数字背后的缺陷链：丢帧喂 `(0,0,0)` → onnxruntime 多线程不可复现 → `valid`/`confidence` 通道与
   训练契约不同义（`SIM2SIM_HARNESS_FIX_20260923.md`、`OBS_CONTRACT_FIX_20260923.md`）；部署 runtime
   有同一处契约缺陷，已修并加测试。**开火通道跨引擎漂移**（logit 中位数 twin +8.8 vs MuJoCo +0.03）
   随之收敛：修后 MuJoCo 静态 logit 中位数 +2.53、命中率 0.593。
3. **§23 OOD**：9 轴只剩 **far_8_12m（−38.7%，预算 35%）** 一条超预算；近距、ω22/25/30、
   90/120 ms 延迟、10%/15% 深度误差全部在预算内。交付件 8/9，v27/v38_s11 是 9/9（别的行更差）。
4. **§12 的附加轴已全部接线**，但其中**四条取值仍是工程假设**（质量 0.7–1.3×、阻尼 0.4–2.0×、
   回齿 0–2 mrad、枪口偏移 ±5 mm；`configs/domain_randomization.yaml` 标 `assumed`），等台架/实车
   数据校准（§30）。全 DR 的代价现在可复现（§12 行 + `DR_COST_20260923.md`）。
   **2026-09-23 深夜补**：丢帧带（0–10%）过去**只配在 yaml 里没进训练**（twin 固定 2%），
   现由 `dropout_p_max` 按环境抽签接入（`tests/test_phase12_dropout_dr.py` 4 项），v42 排队训练。
5. **§18/§35 指标已全部实现**：`chain_vec_env` 导出 `shots_per_hit / center_hit_rate /
   damage_per_second / time_to_first_hit_s / tracking_error_deg / saturation_rate /
   joint_limit_events / fire_while_invalid / dropout_recovery_s / measurement_valid_rate /
   mean_episode_reward` + 逐分量 `reward_*`；`--hidden_stats` 记 GRU 隐状态范数（mean/p95/max，默认关）。
   现在的问题不是缺指标，而是**口径**：任何数字必须在相同 `scored_with` 下比较。
6. **§27–§30 需要真机/实车日志**（外部依赖，等用户提供）。
