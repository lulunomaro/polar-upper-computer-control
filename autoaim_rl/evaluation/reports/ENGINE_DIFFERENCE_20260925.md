# 引擎差异报告（goal §21，2026-09-25）：同一裁判、同一把尺子

目标书 §21 要求一份"差异报告"（两边命中率、跟踪误差、电机响应、延迟灵敏度、自转表现）。原来的
"跟踪误差"两栏**不同义**（twin 报全程平均跟踪误差，harness 报开火时刻分位数，且后者的均值里含约 1.7°
的合法弹道抬升），所以这一版换成两引擎都能算、且与命中直接相关的度量：**板平面脱靶距离（mm）**。

工具 `scripts/probe_engine_difference_report.py`：对 `sim2sim_acceptance_table.scenario_rows()` 的每一行
（与 §22 表同一份清单），跑 twin 的 **Δ≡0 + 一直开火**消融与 harness 的 `BaselinePolicy`，把两边**实际发射的
每一发**（twin 从自己释放的弹丸取，harness 从新增的 `shot_log` 钩子取）交给**同一个裁判**——
`evaluation/projectile.py` RK4（`dt=1e-4`）——重判，输出产物 `engine_difference_report.json`。

协议：训练桶距离分位数 `[0.655, 1.755, 4.703, 9.612] m`、4 s、harness 3 种子、twin `dr_scale=0`、128 环境；
每行最多抽 300 发送裁判。

| 场景 | twin 自判 | twin 裁判 | twin 脱靶 p50 | harness 自判 | harness 裁判 | harness 脱靶 p50 |
|---|---|---|---|---|---|---|
| Static | 0.788 | **0.860** | **13 mm** | 0.861 | **0.863** | **18 mm** |
| Translation | 0.312 | 0.520 | 75 mm | 0.147 | 0.370 | 2211 mm |
| 5 rad/s spin | 0.370 | 0.607 | 66 mm | 0.322 | 0.394 | 2365 mm |
| 10 rad/s spin | 0.443 | 0.493 | 3539 mm | 0.367 | 0.367 | 2815 mm |
| 15 rad/s spin | 0.331 | 0.390 | 3955 mm | 0.399 | 0.387 | 2313 mm |
| 20 rad/s spin | 0.457 | 0.487 | 3511 mm | 0.366 | 0.393 | 2447 mm |
| Spin + move | 0.349 | 0.507 | 76 mm | 0.188 | 0.326 | 2682 mm |
| Spin reversal | 0.383 | 0.590 | 67 mm | 0.449 | 0.423 | 2006 mm |
| PnP dropout 10% | 0.443 | 0.493 | 3539 mm | 0.314 | 0.377 | 2259 mm |
| High latency 120 ms | 0.358 | 0.393 | 4100 mm | 0.430 | 0.380 | 2191 mm |
| Low bullet speed 18 m/s | 0.408 | 0.567 | 72 mm | 0.357 | 0.386 | 1452 mm |

## 读法（只对不自转的行成立）

* **Static 行**：消融口径下两边几乎一致——twin 0.788（裁判 0.860）对 harness 0.861（裁判 0.863），
  脱靶中位 13 对 18 mm。也就是说"twin 的 Static 差"主要不在 Δ≡0 基座，而在**策略自己把基座用坏了**：
  §22 里 twin 策略 0.543 < 它自己的 Δ≡0 0.643，而 harness 策略 0.881 ≈ 它的 Δ≡0 0.906。
* **自转行的脱靶距离不可引用**：裁判用的是"发射时刻的板快照"判定（同一把尺子），而自转目标在 0.06-0.2 s
  飞行里会转过 0.5-4 rad，所以那些 2-4 m 的 p50 是度量定义的产物，不是瞄准质量的证据，**不要拿这些数字下结论**。
  2026-09-25 试着把裁判换成"按命中时刻的板"判定，结果卡在一个真实的不对称上：harness 的环是确定性模型
  （`ChainTargetRing`，可精确重建，`shot_log` 现在会带上它的全部参数），而 **twin 的环不能从单拍状态重建**
  ——`spin_flip_per_s = 0.15` 会让它随机反向（B1 那份工作测到 4 s 回合里约 45 % 会反向），单拍读不出翻转
  时刻。若只给 harness 用运动学裁判、twin 用快照裁判，两列就又是"不同的题"——正是这一族报告要避免的错误。
  因此裁判保持同一把快照尺，`referee(use_motion=...)` 的参数保留给将来（twin 若能提供确定性的重放钩子，
  或记录翻转事件，就能两边同时切换）。
* twin 自判与裁判在 Static 行的 0.07 差距（0.788 对 0.860）值得继续查：两边都是扫掠测试，差异可能来自
  twin 的 10 ms 采样（每步只测一段）与裁判 1e-4 的密集采样对**板的容差边缘**的判定差；这条还没定量。

## 复现

```bash
PY=.venv-isaaclab/Scripts/python.exe
$PY scripts/probe_engine_difference_report.py --seconds 4
$PY simsim_mujoco/sim2sim_eval.py --policy baseline --spins 0 --seconds 4 --seeds 0 1 2 \
    --base_lead ring_track --distances 0.655 1.755 4.703 9.612    # 独立复算 pooled 0.861
```
