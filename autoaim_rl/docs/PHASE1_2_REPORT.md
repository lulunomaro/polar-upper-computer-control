# Phase 1–3 交付报告（TASK 3–9 + PID + 虚拟 PnP + 端到端 dry-run）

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

## 4. 仍未完成（诚实列出，按目标书顺序）

| 任务 | 状态 |
|---|---|
| TASK 10 最小 Isaac Lab（固定目标 + yaw/pitch gimbal，观测换成新 spec） | 未开始（现有 `isaac/autoaim/autoaim_env.py` 仍是旧 50 维观测，需改为调用 `ObservationBuilder` + `Gimbal` + `BallisticSolver`） |
| TASK 11 PID step/sine 跟踪验证（`control/pid.py`） | **完成**：49 项测试通过，见上表 |
| TASK 12 Virtual PnP Sensor（σ_depth=f(distance)、burst dropout、outlier） | **完成**：11 项测试，深度噪声随距离线性增长（8 m/1 m ≈ 8×，实测 8.0±2.5） |
| TASK 13 端到端 dry-run 链路 | **完成**：6 项测试；静止靶 81–86% 命中，自转靶 0%（Baseline A 极限，已固化为回归） |
| TASK 14 Recurrent PPO(GRU) + 非对称 Critic | 未开始（目标书要求 7–13 全绿后才开始） |
| Actor 观测与现有 50 维环境的统一 | 现有 `autoaim_vec.py` 仍是旧的 50 维（含速度导出特征），需要改成调用 `ObservationBuilder` |
| MuJoCo sim2sim、ONNX(hidden state)、报告产物 | 未开始 |
| Baseline B（EKF/旋转模型） | 未开始（目标书 §19 要求，用来对照 RL 的增益） |

**已知风险**：现有生产训练（v13/v14，50 维 MLP）与新 spec 的观测/动作定义不一致，
目标书要求以新 spec 为准；在 TASK 10–13 通过前不应再用旧定义训练。

**新增未决项（需要实车日志才能定）**：

1. **yaw 轴峰值速度对不上**：台架 0.2 rad 阶跃峰值 0.41 rad/s 对应"很慢"的轴（J≈1.4 kg·m²），
   但同样的台架记录又说它能以 ~2 rad/s 跟随目标、误差 0.045 rad（要求 J 小得多）。
   两者不能同时成立，说明台架那次 step 用的等效 kp/限速与现在 yaml 里的不一致。
   影响：仿真里 yaw 轴对**快速目标**比实车更迟钝。需要一份原始台架日志（时间-角度-速度）来定标。
2. **摩擦/静摩擦的符号依赖**：现在用平滑 `tanh` 近似；若实车在极低速有明显爬行，需要按日志换成
   Stribeck/Karnopp 模型。
