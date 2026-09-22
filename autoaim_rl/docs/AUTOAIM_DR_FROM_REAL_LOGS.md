# 自瞄域随机化（DR）来源对照表

本表把 `lulunomaro/polar-upper-computer-control`（Sentinel RMCS 上位机化迁移仓库）里记录的
**真机故障与实测数据**逐条映射到训练环境 `isaac/autoaim/autoaim_vec.py::DrCfg` 的随机化参数。
原则：DR 范围只取实测值，不做主观放宽；每条都标出证据出处。

## 1. 感知链路（相机 → 检测 → PnP → EKF → bridge）

| 真机记录（出处） | 实测数字 | DR 参数 | 训练范围 |
|---|---|---|---|
| 等效闭环延迟（`analysis/agent_D_control.md` §3：相位斜率 + 一阶+纯延迟拟合） | 57–85 ms，保守 0.12 s | `latency_s` | 0.040–0.120 s（每回合按环境采样） |
| 相机帧率（`AUTO_AIM_INTEGRATION.md`：24 fps 与 40 fps 录段） | 24–40 Hz | `update_hz` | 24–45 Hz（观测零阶保持） |
| 方向抖动（§5 风险说明：相机 0.006~0.02 rad 级） | 0.006–0.02 rad | `angle_sigma_rad` | 0.002–0.020 rad |
| 单帧漏检（`AUTO_AIM_INTEGRATION.md`：`loss-confirm-frames` 滤 0/1 抖动） | 单帧 | `glitch_p` | 每帧 1%–5% |
| **长丢靶**（同上：一次丢靶时长中位 0.69 s、最长 5.98 s） | 0.69 s / 5.98 s | `loss_per_s`, `loss_dur_s` | 0.05–0.20 次/s，持续 0.30–3.00 s |
| 丢靶后保持（`AIM_SAFETY.md`：`search_hold_sec` 1.0、`loss-hold-sec` 0.30） | 0.30–1.0 s | `hold_last_s` | 0.30–1.00 s（保持旧方向，之后报无目标） |
| 重捕确认（`AUTO_AIM_INTEGRATION.md`：`reacq_confirm_sec` 0.40→0.25） | 0.25 s | `reacq_confirm_s` | 0.15–0.35 s |
| **假目标**（`s3 报告`：172 次 / 49.1 次每分钟，幅度 p50 22.6°/p90 44.7°，持续 p50 130 ms/p90 438 ms） | 见左 | `false_per_s`, `false_angle_rad`, `false_dur_s` | 0.2–1.5 次/s，0.20–0.80 rad，0.13–0.44 s |
| 帧-IMU 时差（`s5 报告`：δ=5 ms 贡献 RMS 0.326°） | 5 ms | 含在 `latency_s` 内 | — |
| **量测年龄补偿**（真机 bridge 显式补 `delay_ms`，EKF 把状态外推到当前时刻） | — | `meas_age` | 每帧记录采集时刻，火控提前量按"飞行时间 + 帧年龄"外推（补上后老师 36.2%→36.8% 命中） |
| 置信度门控（`autoaim_config.yaml`：`min_confidence 0.5→0.65`） | — | 由 `glitch_p`/`false_*` 近似 | — |

## 2. 云台 / 电机（分轴特性）

| 真机记录 | 实测数字 | DR 参数 | 训练范围 |
|---|---|---|---|
| yaw 闭环带宽（`agent_D_control.md` §3：−45° 在 1.0 Hz，−90° 在 1.6–2.5 Hz） | 1.0–1.9 Hz | `bandwidth_hz` | 0.8–1.9 Hz（一阶滞后 τ=1/2πf） |
| pitch 轴"动起来跟不上"（`CHANGELOG` 2026-09-20 调参、重力前馈辨识） | 比 yaw 慢 | `pitch_bandwidth_hz` | 0.6–1.4 Hz |
| yaw 实际角速度（`agent_D_control.md` §4：`\|yaw 速率\| p95` = 1.6–2.8 rad/s；`yaw_angle_max_out` 3.0→2.0） | 1.6–2.8 rad/s | `yaw_rate_max` | 1.6–3.0 rad/s |
| pitch 力矩/刚度受限 | — | `pitch_rate_max`, `pitch_acc_max` | 1.0–2.5 rad/s，40–150 rad/s² |
| yaw 几乎无摩擦、需要快速刹车（`每 N·m/s`、`yaw_max_torque_slew 20`） | 0.2 N·m → 3 rad/s / 0.03 s | `yaw_acc_max` | 60–200 rad/s² |
| CAN 大小端/零点类故障（`CHANGELOG`：`0.02` 指令被放大到约 `0.24`） | ~12× 量级 | `gain_err` | 0.85–1.15（保守；极端故障不进 DR） |
| IMU 零位/安装偏置（`agent_D_control.md` §1：每段恒定偏置，分析前必须去偏置） | 每段常数 | `yaw_bias_rad`, `pitch_bias_rad` | 0–0.010 rad |
| BMI088 轴映射串轴（`CHANGELOG`：修复 pitch/roll 串轴） | — | `cross_talk` | 0–0.05 |
| 反馈量化（`motor_publish_rate` 250→1000 Hz，4 ms 量化） | 0.4–2 mrad | `feedback_quant_rad` | 0.0004–0.0020 rad |

### 2.1 力矩级执行机构（不只限速，整条力矩链都随机化）

云台按"速度环 PI → 力矩上限 → 力矩变化率 → 摩擦/静摩擦/重力 → 加速度 → 速率上限"建模，
下面每个量都按环境采样：

| 真机记录 | 实测数字 | DR 参数 | 训练范围 |
|---|---|---|---|
| yaw 几乎无摩擦（`0.2 N·m → 0.03 s 到 3 rad/s`）→ 反推转动惯量 | J ≈ 0.002 kg·m² | `j_yaw` | 0.0015–0.0040 kg·m² |
| pitch 带重力负载、比 yaw 钝 | — | `j_pitch` | 0.0020–0.0060 kg·m² |
| 力矩上限（`力矩上限 1.0 → 1.5 N·m` 调参记录） | 1.0–1.5 N·m | `torque_max_yaw` | 0.50–1.50 N·m |
| pitch 力矩受限、要加刚度 | — | `torque_max_pitch` | 0.30–1.00 N·m |
| yaw 力矩变化率（`yaw_max_torque_slew_nm_s: 20`） | 20 N·m/s；用 4 N·m/s 时 `+0.5→−1.0` 要 0.375 s | `torque_slew_yaw` | 4–20 N·m/s |
| pitch 力矩变化率 | — | `torque_slew_pitch` | 3–15 N·m/s |
| 速度环带宽（内环，比外环 1.0–1.9 Hz 快一个量级）| 3–15 Hz | `vel_bandwidth_hz`（kp = J/τ） | 3–15 Hz |
| PID 有条件积分 + 输出限幅 + 抗饱和（`max_iout`、`积分上限 0.02/0.03`） | — | `vel_integral_s`, `vel_int_limit` | 0.05–0.25 s，0.05–0.50 rad |
| yaw 摩擦/静摩擦 | 近零 | `friction_yaw`, `stiction_yaw` | 0.003–0.020 / 0.005–0.030 N·m |
| pitch 静摩擦（`pitch-id` 辨识中发现是静摩擦而非纯重力矩） | — | `friction_pitch`, `stiction_pitch` | 0.010–0.050 / 0.020–0.080 N·m |
| pitch 重力力矩（`pitch-id` 重力前馈辨识） | ≤ 1.0 N·m 量程内 | `gravity_torque_pitch` | 0–0.15 N·m |

## 3. 弹道 / 火控

| 真机记录 | 实测数字 | DR 参数 | 训练范围 |
|---|---|---|---|
| 弹速可配（参考工程 `bullet_speed`，真机用测速仪标定后写入火控） | 每台一个已标定值 | `bullet_speed_nominal` + `bullet_speed_spread` | 标称 23.8–26.3 m/s（每台不同，火控知道自己的值）+ 真实弹速 = 标称 ±2–5%（标定残差）。**注意**：把弹速当成"固定 25 m/s vs 真实 22–28 m/s"来建模，等于模拟一把没标定的枪——实测命中率会掉到 12.8%（见验收记录 §4 的 OOD 表），改成"已标定 + 小残差"后 40.0% |
| 触发到出膛延迟 + `delay_ms` 补偿 | 数 ms | `fire_delay_s` | 0–0.020 s |
| 丢靶继续泼弹（`AIM_SAFETY.md`：丢目标后只要 fire=1 就继续打） | 事故 | 奖励项 | 未跟踪时开火额外惩罚 |

## 4. 由这些故障直接导出的两个训练设计

1. **瞄准奖励按 tracking 门控**：不加门控时智能体会自发学会真机记录里的同一事故
   （"丢目标后云台大幅度转动、完全丢掉目标"）——因为盲扫能降低**期望**瞄准误差。
   门控后"丢靶就守住"成为最优。
2. **提前量必须用旋转模型**：真机误差分解显示，目标一快转误差就跳到 150–223 mrad 中位，
   主因是"参考动得太快、云台跟不上"。在训练里用匀速外推的提前量，命中率会卡在 ~15%
   （实测 k=1..8 全部平台化）；换成按估计转速外推（等价于 EKF 的状态传播）后，命中率
   直接到 34%，角误差 2.8°→1.3°。

## 5. 复现命令

```powershell
# DR 开关对照 + 多控制器基线
.venv-isaaclab\Scripts\python.exe isaac\autoaim\bench_autoaim_dr.py
# 老师（解析火控）参数扫描
.venv-isaaclab\Scripts\python.exe isaac\autoaim\bench_teacher.py
# 蒸馏 + 评估
.venv-isaaclab\Scripts\python.exe isaac\autoaim\train_autoaim_bc.py --teacher_k 8 --spin_scale 1.0 --out logs\isaac_autoaim\autoaim_bc_v2.pt
# Isaac Lab 训练（暖启动）
.venv-isaaclab\Scripts\python.exe isaac\autoaim\train_autoaim_ppo.py --num_envs 4096 --init_actor logs\isaac_autoaim\autoaim_bc_v2.pt --actor_std 0.02 --freeze_actor_iters 50 --headless
```
