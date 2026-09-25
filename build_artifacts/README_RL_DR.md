# 实车自瞄与执行器记录：RL 域随机化参考

本目录归档了 2026-09-22 至 2026-09-25 的 151 份实车 CSV。`RL_DR_MANIFEST.csv` 列出每份文件的路径、字节数、SHA-256 和原始列名；可用 `python analysis/build_rl_dr_manifest.py` 重建。仓库中的 `analysis/D_*.csv` 和 `analysis/sim/` 已另行版本化，属于**分析/仿真派生数据**，请勿当作独立实测样本重复训练。

| 路径 | 内容 | 使用提示 |
| --- | --- | --- |
| `aa_trace*.csv`, `autoaim_live_20260922*.csv`, `round*.csv` | 自瞄控制、目标角、云台状态的多轮记录 | 通过 `out_active`/`output_active` 和 `aim_mode` 过滤有效跟踪；各轮参数不同 |
| `near_fast_20260923/*_frames.csv`, `*_trace.csv`, `v15_pitch/*.csv` | 约 60 cm 快速举板、画面边缘、俯仰、不同力矩测试 | 帧记录与控制记录需按各自时间列和配套 `*_clock.json` 对齐；部分测试为云台输出关闭 |
| `pitch*.csv`, `yaw*.csv`, `pitchcal*/`, `pitchdir/`, `pitchhand/`, `signcheck/` | 云台方向、重力、阶跃、软限位和校准 | 其中有短时辨识试验，不代表正常自瞄模式 |
| `rc_gimbal_20260924/*.csv` | ROS `GimbalState` 原始 echo 转换的手动 1.8/2.0/2.2 rad/s 及自瞄 2.0 rad/s 记录 | `ros_stamp_ns` 是消息 ROS 时间戳；每份文件含启停前后样本，按 `output_active` 过滤；2.2 自瞄数据见下一行 |
| `autoaim_20260924_22/`, `autoaim_20260924_10px_kp18_22/`, `autoaim_20260924_coast12_10px_22/`, `autoaim_20260924_coast15_10px_22/` | 2.2 rad/s 自瞄与 10 px 视觉边缘带、短时丢检滑行的对比记录 | 含输出关闭时段；逐轮运动方式未标定，不能把检出率差异直接当参数收益。详见 `analysis/AUTOAIM_20260924_YAW.md` |
| `autoaim_multi_ekf_single_20260925/`, `autoaim_multi_ekf_single_repeat_20260925/`, `autoaim_multi_ekf_single_synced_20260925/` | 多板模式下仅一块实体板的三轮视觉、目标与云台状态记录 | 全部云台输出关闭；前两轮动作与记录不同步，只能用于诊断采集问题。第三轮同步移动约 14 秒，可验证单板回退输出连续性，不能证明真实多板关联或闭环性能。详见 `analysis/AUTOAIM_MULTI_EKF_20260925.md` |
| `bench_motor_sweep/`, `bench_motor_longsweep/` | M3508+C620 空载电机电流/转速与摩擦辨识 | **不是云台 GM6020 的测量**；只可作为模型形式或宽泛先验，不应照抄摩擦系数 |

`*_clock.json`、`*_metrics.json`、配置 YAML 和台架报告与 CSV 同目录，保留采集条件及已知时间基准。逐帧数据的 `exposure_ns` 在部分采集中可能是**接收时间的占位值**；例如 `camera_diagnostic_v5_clock.json` 明确记录只有 RTSP 接收时间、未标定传输延迟。不能仅凭列名把所有 `exposure_ns` 视为真实曝光时刻，也不能直接跨不同机器的单调时钟相减。`t` 通常是单次记录的相对/单调秒，`ros_ns` 与 `ros_stamp_ns` 属 ROS 时钟；具体以采集脚本和配套 clock 文件为准。

噪声/延迟参考在 `analysis/D_*.csv`、`analysis/sim/s5_sync_*.csv` 和 `analysis/sim/s5_sync_report.md`。S5 中的 `δ_baseline ~ U[0,10] ms` 是**蒙特卡洛先验**，不是测得的相机到 IMU 绝对延迟；旧日志缺少完整曝光与 IMU 主机时间戳，无法从它们唯一标定该值。`near_fast_20260923` 的特定有电轮次曾测得帧接收/处理链路的统计量，但不得外推为所有轮次、全链路曝光到控制延迟。训练时建议把已测样本分布与待验证的延迟先验分开标记。

`bench_motor_longsweep/FRICTION_MODEL.md` 给出 M3508 空载辨识的摩擦与随机化建议，并写有电压、温度和未测母线电压等限制。云台 yaw/pitch 的真实模型应优先由 `pitch*.csv`、`yaw*.csv` 和追踪记录重新辨识。

2026-09-24 用户现场反馈手动 yaw 2.2 rad/s 比 2.0 rad/s 更合适且平稳，拨弹盘未动；这些是操作反馈，不是已标注在每个采样上的定量标签。同日晚间完成 2.2 rad/s 自瞄及丢检补偿复测并部署持久配置。`near_fast_20260923/v15_pitch/yaw_14_v27.csv` 是短时 1.4 N·m 对比，现场反馈剧烈抖动，最终配置恢复 1.2 N·m；训练集不应把该轮当常规工作区间。

原始视频、逐帧图片、编译产物和固件镜像未纳入 Git；这一归档提供的是数值日志、配套时钟/诊断元数据和可复现的数据索引。
