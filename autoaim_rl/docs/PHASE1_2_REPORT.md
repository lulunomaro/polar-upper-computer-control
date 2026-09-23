# Phase 1–2 交付报告（TASK 3–9）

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

## 4. 仍未完成（诚实列出，按目标书顺序）

| 任务 | 状态 |
|---|---|
| TASK 10 最小 Isaac Lab（固定目标 + yaw/pitch gimbal，观测换成新 spec） | 未开始 |
| TASK 11 PID step/sine 跟踪验证（`control/pid.py`） | 未开始 |
| TASK 12 Virtual PnP Sensor（σ_depth=f(distance)、burst dropout、outlier） | 未开始 |
| TASK 13 端到端 dry-run 链路 | 未开始 |
| TASK 14 Recurrent PPO(GRU) + 非对称 Critic | 未开始（目标书要求 7–13 全绿后才开始） |
| Actor 观测与现有 50 维环境的统一 | 现有 `autoaim_vec.py` 仍是旧的 50 维（含速度导出特征），需要改成调用 `ObservationBuilder` |
| MuJoCo sim2sim、ONNX(hidden state)、报告产物 | 未开始 |

**已知风险**：现有生产训练（v13/v14，50 维 MLP）与新 spec 的观测/动作定义不一致，
目标书要求以新 spec 为准；在 TASK 10–13 通过前不应再用旧定义训练。
