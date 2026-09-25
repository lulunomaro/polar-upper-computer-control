# 重训配方（2026-09-26，一条命令，已冒烟验证）

这份文档把近几轮挖出的"训练世界 ≠ 真机"缺陷**全部**收进一条命令行。每一项都有实测依据、预期效果与
可证伪判据；跑完之后的验收门禁在最后一节。**没有用户点头不要跑**（约 10 小时、8192 环境那类是另一条线，
这里是 256 环境 x 500 轮的交付配方量级）。

## 命令（已用 1 轮 x 32 环境 x CPU 冒烟跑通，exit 0，15.4 s）

```powershell
$PY = .venv-isaaclab\Scripts\python.exe
$PY scripts/train_recurrent_ppo.py `
    --iterations 500 --num-envs 256 --seed 5 --device cuda `
    --base_lead ring_track --far_frac 0.25 `
    --ring_track_capture_t `
    --command_period_s 0.05 --cmd_latency_s 0.02 `
    --damping_ratio 0.5 1.0 `
    --ballistic_envelope `
    --static_gate_omega 0.5 --static_gate_dwell_s 0.2 --static_gate_estimator id `
    --static_correction_penalty 0.5 `
    --dr_curriculum --dr_extra --dropout_p_max 0.179 `
    --spurious_rate_per_s 0.188 --spurious_rate_max 0.818 `
    --stage_cap 0 --stage_threshold_scale 0.55 `
    --out evaluation/reports/rl_train_retrain_20260926.json `
    --checkpoint checkpoints/best_actor_retrain_20260926.pt
```

冒烟时检查点的 `task` 块逐项记录了：`base_lead=ring_track`、`ring_track_capture_t=True`、
`static_gate_omega=0.5`/`static_gate_dwell_s=0.2`/`static_gate_estimator=id`、
`command_period_s=(0.05,0.05)`、`cmd_latency_s=(0.02,0.02)`、`ballistic_envelope=True`、
`damping_ratio_range=(0.5,1.0)`、`dr_extra=True`、`dropout_p_max=0.179`、
`spurious_rate_per_s=0.188`/`spurious_rate_max=0.818`、`static_correction_penalty=0.5` —— 之后任何评测入口
拿错基座都会被 `common/task_identity.py` 拒绝。

## 每一项为什么在

| 开关 | 依据（本轮实测） | 预期 | 可证伪判据 |
|---|---|---|---|
| `--ring_track_capture_t` | tracker 把延迟报文锚在**到达**时刻 → 提前量少走 ω·L；锚到曝光后基座在 30/90/120 ms 从 0.316/0.399/0.405 升到 **0.409/0.442/0.465**，摆动 0.155→**0.062**（`docs/LATENCY_CURVE_20260926.md`） | 延迟轴变平 | 固定延迟扫描里基座摆动 ≤0.08 |
| `--command_period_s 0.05 --cmd_latency_s 0.02` | NUC 控制环实测 19–20 Hz（`docs/COMMAND_PATH_20260926.md`） | 保真度修复，代价≈0 | 各行的 hit 相对交付臂 ±0.05 内 |
| `--damping_ratio 0.5 1.0` | twin 一阶闭环**任何带宽都不过冲**，真机过冲 **25.8 % ≈ twin-ζ 0.4**（`evaluation/reports/axis_response_compare.json` 的 `mujoco_rigid_pid` 与 `twin_damping_sweep`） | **不是**"两引擎同题"：0.5–1.0 只覆盖 17.5 %→0 % 过冲，即训练一个**比真机软**的世界；下界卡 0.5 是妥协，因为 0.4 档 MuJoCo 列会因一个**俯仰偏置**崩到 0.073（`PLANT_SHAPE_20260924.md`：那是可用 −2° trim 救回的引擎伪影，但该 trim 在交付配置里是灾难） | 形状轴上的退化**方向**与真机一致（twin 的 ζ 扫描从"零损失"变成单调退化），且 MuJoCo 列不崩 |
| `--ballistic_envelope` | solver 包络（0.30–20 m、\|pitch\|≤1.20）此前只有部署侧遵守（`docs/REFERENCE_PARITY_20260926.md`） | 训练世界与真机同题 | 贴脸桶"无解几何"发数 = 0 |
| `--dropout_p_max 0.179` | 实车归档实测 **17.9 %** 的输出节拍没有可用目标（4671 拍里 836 拍，23 段、p95 107 帧；`evaluation/reports/DR_CALIBRATION_REAL_20260924.md`），`configs/domain_randomization.yaml` 已把 `perception.far_dropout_p` 从 `assumed` 改成 `measured`（上界收到 0.179）。但 **twin 训练入口从不读那个文件**，交付臂因此是在固定 2 % 下训的，实测代价 **−16.6 % 命中/回合**（`evaluation/reports/DROPOUT_SENSITIVITY_20260924.md`）；训练入口现在会在没开这个开关时**打印这条差距**（`measured_dropout_band()` 读同一个配置，不许各写一个数） | 训练分布吃掉实测丢检 | 0.179 档相对 0.02 档不崩、曲线单调无断崖 |
| `--spurious_rate_per_s 0.188 --spurious_rate_max 0.818` | **假目标**：真机日志实测 11.27 次/min（在跑）与 49.1 次/min（锁定后条件率）、幅度 p50 22.6°/p90 44.7°、时长 p50 130 ms/p90 438 ms，且桥的滤波器会放 30–69° 的假方向进正常跟踪（`evaluation/reports/REAL_FALSE_TARGETS_20260924.md`）。twin 的模型（Poisson 到达 + 对数正态幅度 + >90° 尾巴 + 对数正态时长）已经按这些 p50 建好，但**默认关、训练入口没有开关**——所以交付臂从没见过假目标；实测代价 **−7 %（静止）/ −11 %（10 rad/s）**，3 倍率下 −16 %/−19 %。现在带是实测的两个读数 [0.188, 0.818] /s（逐环境抽样，语义与丢检带一致；yaml 的 `false_per_s` 0.2–1.5 还留了更高余量） | 训练分布吃掉实测假目标 | 实测率下不崩且重捕时间仍在几十毫秒量级 |
| `--static_gate_omega 0.5 --static_gate_dwell_s 0.2 --static_gate_estimator id` | 部署链的 `regime` 规则此前**只存在于桥与 harness**，twin 一行都没有（`docs/STATIC_GATE_TWIN_20260926.md`）。不训练它，策略就能在"到机器人上会被丢掉的修正"上花容量 | 训练世界 = 机器人运行的规则 | 交付件配对实测：Static 行 +0.076 ± 0.003，自转四行 −0.002 ± 0.003（中性）；重训后 Static 行 policy ≥ 自身 Δ≡0 − 0.02 |
| `--static_correction_penalty 0.5` | 静止行学习修正是纯噪声（部署侧规则关掉它 +0.035，等于解析基座；`STATIC_GATE_20260924.md`） | 策略学会在静止区不添噪声 | Static 行 policy ≥ 自身 Δ≡0 − 0.02 |
| `--dr_curriculum --dr_extra` | §12 的 9 轴（质量/阻尼/回齿/枪口/枪管/PID/散布/离群/2 板）此前训练默认关 | 训练吃到 §12 | OOD 门 9/9，且相对退化 ≤35% —— 交付件在**部署链世界**是 8/9（`far_8_12m` 37.3 %，见 `docs/STATIC_GATE_TWIN_20260926.md` §6），所以这一项同时是"重训必须带上命令通路"的判据 |

**形状轴的校准（2026-09-26 复核）**：两个引擎的旋钮**是同一个量**——harness 的 `--loop_damping` 内部按
`gain = max(1, 0.7/ζ)` 映射（0.6↔1.17、0.4↔1.75），twin 的 `damping_ratio_range` 就是 ζ。但**真机的形状是
ζ≈0.4**（过冲 25.8 %），而配方取 0.5 是**刻意的妥协**：再往下，MuJoCo 列会撞上一个俯仰偏置伪影（不是策略
问题，可用 −2° trim 救，但那个 trim 在交付配置里会毁掉命中率）。所以这一项的预期是"**方向对、覆盖不满**"，
不要读成"两引擎从此同题"。

**两个判断项**（没有实测支撑，属工程取值，写在这里以免被当成结论）：
`--static_correction_penalty 0.5`（依据是"代价 0.75–2.2 命中/回合"的定性结论，不是扫描出的最优值）；
`--stage_threshold_scale 0.55`（依据 v53 用 0.55 + `--stage_cap 0` 时三次升级全 `by gate`，而默认阈值会让它卡在
5 rad/s 阶段）。

## 跑完之后的验收（顺序固定）

```powershell
$PY -m pytest -q                                        # 期望 584+ 全绿
$PY scripts/final_verdict.py --checkpoint checkpoints/best_actor_retrain_20260926.pt `
    --onnx exports/actor_retrain_20260926.onnx --base_lead ring_track --far_frac 0.25 `
    --mujoco_seconds 6 --mujoco_distance_mix --distance_mix --twin_on_grid `
    --ring_track_capture_t --damping_ratio 0.5 1.0 `
    --static_gate_omega 0.5 --static_gate_dwell_s 0.2 --gate_estimator id `
    --command_period_s 0.05 --cmd_latency_s 0.02 --ballistic_envelope
$PY scripts/check_sim2sim_gap.py                        # 期望 exit 0，且 Static 余量 >0.03
$PY scripts/check_ood_budget.py `                       # 期望 9/9（交付件现在是 8/9：far_8_12m 37.3 %）
    --report evaluation/reports/robustness_best_actor_retrain_20260926.json
$PY scripts/check_retrain_acceptance.py `               # 下面四条预登记规则的机器判定（exit 0 = 可替换交付件）
    --candidate evaluation/reports/sim2sim_acceptance_best_actor_retrain_20260926.json `
    --ood evaluation/reports/robustness_report.json
$PY scripts/export_actor.py --checkpoint checkpoints/best_actor_retrain_20260926.pt `
    --out exports/actor_retrain_20260926.onnx --base_lead ring_track
$PY scripts/check_deploy_bundle.py                      # 交付清单闭合（新 ONNX 需入清单）
```

`final_verdict.py` 现在也跑第 5 步：**实测条件表**（相机延迟 / 可用率 / 失明段 / 假目标 / 带宽），
在同一套链开关下打分，候选写 `evaluation/reports/real_conditions_<tag>.json`——它就是上真机前最该看的那张表，
以前要人手记着单独跑。

**预登记的判决规则**（跑之前定好，避免事后挑口径）：新臂只有在下面四条**同时**成立时才替换交付件——
① §22 十一行全部在 0.15 预算内且 **Static 余量 >0.03**（门关世界的交付件只有 0.004；部署链世界是 0.036）；
② Static 行的策略**不再低于自身解析基座**（交付臂是 0.709 vs 0.826）；
③ OOD 门 9/9 且最差轴相对退化 ≤35%（交付件在**部署链世界**是 8/9，`far_8_12m` 37.3 %，见
`docs/STATIC_GATE_TWIN_20260926.md` §6）；  
④ 自转四行（5/10/15/20 rad/s）相对交付臂**不退化**（各自 ±0.03 内）。

这四条**不是**跑完由人眼判：`scripts/check_retrain_acceptance.py` 是它们的实现（上面验收链里那一步），
退出码 0 才算过；拿交付件的产物跑它，今天会如实报 `NOT ACCEPTED`——规则 2（Static 头 −0.042）与规则 3
（`far_8_12m` 37.3 %）不过，另两条过。先有基线，再谈新臂。

## 不在配方里的（等用户拍板）

* **B1：观测 21→22（加入 ω）** —— 会作废现有检查点与 ONNX 契约，设计见 `B1_DESIGN_20260924.md`；
* 现场采集 4 条（必须带距离/量纲列 + 曝光/推理完成时间戳）；
* 南理侧在 `fire_control.cpp` 附近发 26 个数到 `/auto_aim/aim_points`。

## 交付件的可复现性（本轮新验证）

从 `checkpoints/best_actor.pt` 重新导出（`scripts/export_actor.py --base_lead ring_track`）得到的 ONNX 与
交付件**输出逐位相同**（aim_mean / fire_logit / hidden_out 的 max|diff| 全为 0.000e+00），sidecar 的
`aim_mean_max_abs_error=5.960464477539063e-08` / `fire_logit=4.76837158203125e-07` /
`hidden=3.2782554626464844e-07` 也逐位一致；字节不同的唯一原因是**外部权重文件名**
（交付件是改名导出，图内写着 `actor_v47_warmfire_s5.onnx.data`，新导出写 `actor.onnx.data`）。
