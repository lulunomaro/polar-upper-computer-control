# twin 线的 DR 覆盖表（2026-09-26）

`configs/domain_randomization.yaml` 是两条训练线共享的 DR 契约，共 **85 条轴**；但 yaml 头部写明的
"yaml ↔ 代码一致性"测试（`tests/test_phase1_configs.py`）只覆盖 **Isaac 线**的 `DrCfg`。twin 线——也就是
交付件 `checkpoints/best_actor.pt` 的来源——有自己更小的世界，而在本轮之前**没有任何机制**在 yaml 新增一条
轴时提醒 twin 漏了它。实测 PnP 丢检带就是这么漏的：配置 2026-09-24 已标成 `measured: 0.0-0.179`，twin 却在
固定 2 % 下又训了两天，代价 **−16.6 % 命中/回合**（`evaluation/reports/DROPOUT_SENSITIVITY_20260924.md`）。

现在每条轴都要在这张表里落一个判定；`tests/test_twin_dr_coverage.py` 会检查：轴集合与 yaml **完全一致**
（多一条、少一条都失败）、表里点名的 cfg 字段与训练开关**真实存在**、以及判定与证据自洽（`wired` 必须有开关、
`fixed`/`absent` 必须写清 twin 拿什么替代）。

## 判定口径

| 判定 | 含义 |
|---|---|
| `wired` | 训练入口有开关能设，**训练世界覆盖它** |
| `cfg-only` | twin 建模了，但没有任何入口能设（评测行还能直接传 cfg） |
| `fixed` | twin 用一个固定值承载它（多为 `configs/robot.yaml` 或代码里的字面量） |
| `absent` | twin 没有对应物；说明栏写它拿什么替代 |

## 计数与结论

| 判定 | 条数 |
|---|---|
| `wired`（训练世界覆盖） | **17** |
| `cfg-only`（建模但无入口） | 18 |
| `fixed`（固定值） | 16 |
| `absent`（twin 不建模） | 34 |
| 合计 | 85 |

（一行速览：wired 17 | cfg-only 18 | fixed 16 | absent 34）

1. **训练世界能控的只有 17 条轴。** 这次把丢检带接上之后，实测过代价的轴都在里面了。
2. **18 条轴 twin 建模了却没有任何入口能设**，其中 3 条（
   `pixel_sigma_px`, `update_hz`, `ring_radius_scale`）是"配置里抄了一份同样的区间"
   ——这就是两个家：yaml 改了，twin 的默认值不会跟着变。
3. **34 条轴 twin 完全没有**，绝大多数是**力矩链、估计器误差与相机内参**：twin 的 `_close_loop`
   文档写得清楚——它用实测闭环带宽代替 PID+电机链，这些轴属于 Isaac 线或不在 twin 的抽象里。
4. **一条"文档说可传、实际没入口"的轴**：`dynamics.bandwidth_hz`。字段注释说默认 0.6–4.0 Hz 是刻意放宽、
   "callers pass the measured range when scoring against reality"，但没有任何入口能传这个区间；实测把它收窄到
   实测的 0.8–1.9 Hz 后，交付件各行的差都在种子噪声内（−0.004/−0.014/−0.009/+0.019，见
   `scripts/probe_bandwidth_band.py`），所以这是**待补的旋钮，不是事故**。
5. 表里还有一类**方向性**差异值得记住：`perception.angle_sigma_rad` 实测 0.002–0.020 rad，而 twin 的默认是
   2–5°（0.035–0.087 rad）——**比真机更吵**；`perception.latency_s` twin 从 5 ms 起，实测从 40 ms 起——
   **多包了更容易的那一档**（5–120 ms 均匀带里约 1/3 的样本比真机实测的 40 ms 下限更轻松）。
   后者已量过（`scripts/probe_latency_band.py`）：把带收窄到实测 40–120 ms，交付件四行里三行的变化在种子
   噪声内（−0.001/−0.015/+0.006），只有 10 rad/s 行 +0.031——一行、一个方向，不编机制。前者还没量。
   前者也量了（`scripts/probe_yaw_noise_band.py`）：把 yaw 噪声换成实测的 0.11–1.15°，四行的变化
   +0.018/−0.007/−0.002/−0.004，全在种子噪声内——**过吵是安全方向，代价测不出来**，所以不要为了这点差
   去改训练分布。


## 全表

| yaml 轴 | twin 判定 | cfg 字段 | 训练开关 | 说明 |
|---|---|---|---|---|
| `camera.fov_h_deg` | absent | — | — | visibility is FACING_COS_THRESHOLD + MAX_PLATE_RANGE_M; no field of view |
| `camera.frame_margin_px` | absent | — | — | no pixel margin in the visibility test |
| `camera.image_px` | absent | — | — | the focal length is the literal 1229 px inside the lateral-noise formula |
| `camera.pixel_sigma_px` | cfg-only | `lateral_sigma_px` | — | the cfg default repeats the same 0.4-1.5 px band |
| `command_path.cmd_dropout_s` | absent | — | — | no command dropout; the twin models measurement dropout instead |
| `command_path.cmd_latency_s` | wired | `cmd_latency_s` | `--cmd_latency_s` |  |
| `command_path.cmd_scale_err` | absent | — | — | no command-scale error; the plant gain is scaled instead (pid_gain_scale) |
| `command_path.control_hz` | wired | `command_period_s` | `--command_period_s` |  |
| `dynamics.bandwidth_hz` | cfg-only | `bandwidth_hz_range` | — | default 0.6-4.0 Hz stays wider than the measured 0.8-1.9 on purpose (documented at the field) and no entry point can pass the measured band; measured cost on the delivered rows is inside seed noise (scripts/probe_bandwidth_band.py) |
| `dynamics.cross_talk` | absent | — | — | no axis cross-talk |
| `dynamics.feedback_quant_rad` | absent | — | — | the twin's feedback is exact |
| `dynamics.friction_pitch` | fixed | — | — | as above |
| `dynamics.friction_yaw` | fixed | — | — | configs/robot.yaml; --dr_extra adds a viscous damping scale |
| `dynamics.gain_err` | wired | — | `--dr_extra` | dr_extra's pid_gain_scale is the closed-loop equivalent (+-20% against the yaml's 0.85-1.15) |
| `dynamics.gravity_torque_pitch` | fixed | — | — | configs/robot.yaml, scaled by mass_frac under --dr_extra |
| `dynamics.j_pitch` | fixed | — | — | as above |
| `dynamics.j_yaw` | fixed | — | — | read from configs/robot.yaml and scaled by mass_frac under --dr_extra; the torque chain itself is the Isaac line's |
| `dynamics.pitch_acc_max` | fixed | — | — | the same acceleration ceiling drives both axes (the yaml's pitch band is narrower) |
| `dynamics.pitch_bandwidth_hz` | absent | — | — | one bandwidth drives both axes |
| `dynamics.pitch_bias_rad` | fixed | — | — | as above |
| `dynamics.pitch_rate_max` | fixed | — | — | the same rate ceiling drives both axes |
| `dynamics.stiction_pitch` | fixed | — | — | configs/robot.yaml |
| `dynamics.stiction_yaw` | fixed | — | — | configs/robot.yaml |
| `dynamics.torque_max_pitch` | fixed | — | — | as above |
| `dynamics.torque_max_yaw` | fixed | — | — | configs/robot.yaml's torque limit; the twin clamps rate and acceleration, not torque |
| `dynamics.torque_slew_pitch` | absent | — | — | as above |
| `dynamics.torque_slew_yaw` | absent | — | — | no torque-slew model (rate/acceleration ceilings) |
| `dynamics.vel_bandwidth_hz` | cfg-only | `rate_bandwidth_hz` | — | the twin's inner rate loop (only active in the second-order branch); its band is 2-12 Hz against the yaml's 3-15 |
| `dynamics.vel_int_limit` | absent | — | — | as above |
| `dynamics.vel_integral_s` | absent | — | — | the twin's inner loop is first order; no integrator |
| `dynamics.yaw_acc_max` | fixed | — | — | hard-coded (60, 200) in reset() = the measured band |
| `dynamics.yaw_bias_rad` | fixed | — | — | configs/robot.yaml's zero bias; the twin adds a fixed measurement bias rather than a DR band |
| `dynamics.yaw_rate_max` | fixed | — | — | hard-coded (1.6, 3.0) in reset() = the measured band |
| `estimator.est_angle_sigma_rad` | absent | — | — | as above |
| `estimator.est_centre_sigma_m` | absent | — | — | estimator-error axes belong to the Isaac line's noisy estimator; the twin's tracker consumes the same measurements the bridge does |
| `estimator.est_omega_sigma_rad_s` | absent | — | — | as above |
| `estimator.est_radius_sigma_frac` | absent | — | — | as above |
| `estimator.est_settle_mult` | absent | — | — | as above |
| `estimator.est_settle_s` | absent | — | — | as above |
| `extrinsics.boresight_pitch_rad` | wired | — | `--dr_extra` | as above |
| `extrinsics.boresight_roll_rad` | absent | — | — | the bore tilt is one angle, not a per-axis roll |
| `extrinsics.boresight_yaw_rad` | wired | — | `--dr_extra` | dr_extra's bore tilt (+-0.2 deg) is the alignment error |
| `extrinsics.muzzle_offset_m` | fixed | — | — | read from configs/robot.yaml's gimbal->muzzle geometry; --dr_extra adds a +-5 mm mount error, which is a different quantity |
| `feedback.feedback_dropout_s` | absent | — | — | no feedback dropout |
| `feedback.feedback_scale_err` | absent | — | — | the twin's feedback is exact |
| `perception.angle_sigma_rad` | cfg-only | `yaw_sigma_deg` | — | the twin's band is 2-5 deg = 0.035-0.087 rad, 3-10x the measured 0.002-0.020 rad -- more noise than reality, not less |
| `perception.blur_dropout_p` | wired | `dropout_p`, `dropout_p_max` | `--dropout_p_max` | the twin has one dropout channel, so blur and far share the flag |
| `perception.false_angle_rad` | cfg-only | `spurious_amp_median_deg`, `spurious_amp_sigma_deg`, `spurious_tail_p` | — |  |
| `perception.false_dur_s` | cfg-only | `spurious_dur_median_s`, `spurious_dur_sigma` | — |  |
| `perception.false_per_s` | wired | `spurious_rate_per_s`, `spurious_rate_max` | `--spurious_rate_per_s`, `--spurious_rate_max` | band semantics like the dropout axis: the real logs read 11.27/min while operating and 49.1/min conditional on being locked, so the recipe sets the band [0.188, 0.818] /s |
| `perception.far_dropout_p` | wired | `dropout_p`, `dropout_p_max` | `--dropout_p_max` |  |
| `perception.glitch_p` | cfg-only | `dropout_p`, `burst_frames` | — | single-frame glitches fold into the dropout/burst model |
| `perception.hold_last_s` | absent | — | — | the twin coasts on the last aim direction with no configurable hold window |
| `perception.latency_s` | cfg-only | `min_latency_s`, `max_latency_s` | — | scenario rows set it; the twin default 0.005-0.12 is wider than the measured 0.040-0.12, i.e. it also trains the easier case |
| `perception.loss_dur_s` | cfg-only | `outage_len_s` | — | as above, the outage length |
| `perception.loss_per_s` | cfg-only | `outage_period_s` | — | different parametrisation: a periodic outage length/period, not a loss process with a rate |
| `perception.pos_sigma_m` | absent | — | — | PnP noise enters as pixels (lateral) plus a depth fraction; there is no metre-valued position noise knob |
| `perception.reacq_confirm_s` | absent | — | — | no re-acquisition confirm delay; the tracker seeds on the first fresh frame |
| `perception.update_hz` | cfg-only | `camera_hz_range` | — | the cfg default repeats the same 24-45 Hz band |
| `shooter.bullet_speed_nominal` | cfg-only | `bullet_speed_mps` | — | cfg field only; scenario rows and eval flags set it |
| `shooter.bullet_speed_spread` | cfg-only | `bullet_speed_spread` | — |  |
| `shooter.drag_coeff` | absent | — | — | the twin's reward projectile integrates without drag; the solver's reference is the drag-free closed form |
| `shooter.fire_delay_s` | cfg-only | `fire_delay_s` | — |  |
| `shooter.gravity_scale` | absent | — | — | gravity is the literal 9.81 |
| `shooter.ttl_scale` | absent | — | — | the projectile time-to-live is the literal 3 s |
| `spec_only_not_wired.backlash_rad` | wired | — | `--dr_extra` | backlash 0-2 mrad |
| `spec_only_not_wired.burst_dropout_frames` | cfg-only | `burst_frames` | — |  |
| `spec_only_not_wired.damping_frac` | wired | — | `--dr_extra` | damping_scale 0.4-2.0 |
| `spec_only_not_wired.depth_sigma_frac` | cfg-only | `depth_sigma_frac` | — | the yaml section says it is not wired into the Isaac DR; the twin does read it |
| `spec_only_not_wired.dispersion_mrad` | wired | — | `--dr_extra` | 0-3 mrad muzzle dispersion |
| `spec_only_not_wired.mass_frac` | wired | — | `--dr_extra` | mass_frac 0.7-1.3 |
| `spec_only_not_wired.outlier_p` | wired | — | `--dr_extra` | dr_extra's 2 % gross outliers; the rate itself is a literal |
| `spec_only_not_wired.pid_gain_frac` | wired | — | `--dr_extra` | pid_gain_scale 0.8-1.2 |
| `spec_only_not_wired.timestamp_jitter_s` | absent | — | — | no timestamp jitter in the latency model |
| `target.armor_h_scale` | absent | — | — | as above |
| `target.armor_tilt_rad` | absent | — | — | no plate tilt |
| `target.armor_w_scale` | absent | — | — | plate size is fixed (ring_radius_m / plate_height_m) |
| `target.distance_m` | wired | `distance_m`, `near_frac`, `far_frac` | `--near_frac`, `--far_frac` |  |
| `target.height_lateral_m` | absent | — | — | no lateral plate offset |
| `target.linear_speed_mps` | cfg-only | `target_speed_mps` | — | the band is only reachable from cfg; --target_motion picks the mode |
| `target.radius_forward_scale` | absent | — | — | one ring radius, not forward/lateral scales |
| `target.radius_lateral_scale` | absent | — | — | as above |
| `target.ring_radius_scale` | cfg-only | `ring_radius_frac_range` | — | the cfg default repeats the same 0.92-1.08 band |
| `target.spin_rad_s` | wired | `spin_rad_s` | `--spin_max` |  |
| `twin_closed_loop.damping_ratio` | wired | `damping_ratio_range` | `--damping_ratio` |  |

## 复现

```powershell
python -m pytest tests/test_twin_dr_coverage.py -q   # 5 条：完整性 + 字段/开关存在 + 判定自洽
python tests/test_twin_dr_coverage.py                # 打印上面这张表
python scripts/probe_bandwidth_band.py               # 那张"文档说可传、实际没有入口"的轴值多少
```

新增 yaml 轴时的规矩：先跑 `tests/test_twin_dr_coverage.py`，它会以"missing from the table"失败，逼你在
这张表里给它一个判定——要么接到 twin（wired），要么写明为什么 twin 不需要它。
