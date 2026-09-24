# 实车归档 → DR 标定：这一步真的能标出什么（2026-09-24 晚）

用当晚归档的 `build_artifacts/autoaim_20260924_10px_kp18_22/` 跑通了 §30 的链路：

    scripts/adapt_real_archive.py --trial <trial> --out <events.csv>
    scripts/calibrate_dr_from_log.py --log <events.csv> --out <proposal.json>

## 实测

| 量 | 结果 |
|---|---|
| 可用检测帧（`ctrl>0.5`） | **3836** |
| 指令样本 | 4671 |
| 发射事件 | **0** |
| 丢检率 | **17.9%**（4671 个输出节拍里 836 个无可用目标） |
| 丢检段 | 23 段，均值 36.3 帧，p95 **107 帧**（≈1.07 s），最长 405 帧 |
| 输出节拍中位 | **9.996 ms**（≈100 Hz） |

## 标定建议（工具输出，未自动改动配置）

| 配置项 | 当前值 | 实测建议 |
|---|---|---|
| `perception.far_dropout_p` | `{min 0.0, max 0.25, source: assumed}` | `{min 0.0, max 0.179}` |
| `perception.blur_dropout_p` | 同上 | 同上 |

也就是说**原来的工程假设（0–25%）是对的**，实测 17.9% 落在区间内；现在可以把这两条从 `assumed` 改成
`measured`，并把上界收到 0.179。这是本次归档唯一能真正标定到的一条轴。

## 这批数据**不能**标定的，以及为什么（逐条给理由）

1. **视觉延迟**：`bag_ns` 是 ROS bag 接收时间，归档没有标定过的曝光时刻（README 明确说部分
   `exposure_ns` 是接收时间占位值）。所以适配器**故意不发 `t_capture`**——延迟轴因此返回空，而不是
   报一个假 0。工具如实返回 `vision_latency_s` 缺失。
2. **相机帧率**：上面那个 9.996 ms 是"输出节拍"，而 `/sentry/autoaim_out` 是 RMCS executor 的**心跳**，
   不等于相机曝光率。所以它**不能**用来标定 `perception.update_hz`，尽管数值看上去很"干净"。
3. **火力延迟 / 弹速 / 散布**：本轮**发射节点没有运行**，归档里没有任何 speed/delay/impact/muzzle 列，
   适配器发出 0 条 shot 事件。这三条轴仍是 `assumed`。
4. **距离**：归档记录的是**单位方向**（模长中位数 1.00000），没有距离列，所以 `range_m` 缺失。
5. **电机速率增益**：算出来 n=5518、均值 0.148、标准差 **2.35**、范围 −37…+30——**噪声主导，不可用**。
   原因是这套系统下发的本来就是**位置**指令（`cmd_yaw`），我用它做有限差分当"指令速率"，在 100 Hz 上
   被量化与抖动淹没；要标这条轴需要一份**速度指令**（或力矩）记录。

## 同轮发现并修掉的一处工具缺陷

`calibrate_dr_from_log.py` 的"实测轴 → 配置键"映射表指向的是**yaml 里根本不存在的键**：
`system.vision_latency_ms`、`shooter.fire_delay_ms`、`shooter.bullet_speed_mps`、
`shooter.dispersion_mrad`、`sensor.dropout_p`。后果是每条建议的 `current` 都是空的 `{}`——而
"把实测分布和配置当前假设值并排给你看"正是这个工具存在的理由。已改成 yaml 的真实键
（`perception.latency_s`、`shooter.fire_delay_s`、`shooter.bullet_speed_nominal`、
`spec_only_not_wired.dispersion_mrad`、`perception.far_dropout_p` / `blur_dropout_p`），并把测试从
"断言旧键名"升级为**断言键必须能在 yaml 里解析**（更强的性质，旧测试正是把错误固定下来的那一个）。