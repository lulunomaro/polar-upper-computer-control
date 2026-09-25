# ring_track 转速估计：逐帧修好（goal §3 / §22，2026-09-25）

## 结论

twin（训练环境）和部署桥（`deployment/pnp_bridge.py`）重建的 `ring_track` 基座有两个缺陷，两个都会
直接改变"基座提前量"，而 actor 输出的正是叠在这个基座上的残差：

1. **分母用错**：相位是**相机帧**之间变化的，分母却是一个**控制拍**（10 ms）。24–45 Hz 相机下速率被
   放大约 frame/tick ≈ 3–4 倍，而且非 fresh 拍也在做混合合，速率在帧内来回过冲、换向。
2. **相位参考被 coast 过**：差分时减的是"上一帧相位 + ω̂·Δt"，所以 `omega_meas` 是 innovation
   （ω_true − ω̂），0.5 混合于是收敛到**真实速率的一半**。

第三层问题（未修，已定性）：高自转下"最正对的那块板"会换板，逐帧相位差会跳 ±90°，所以 10/20 rad/s 的
速率估计偏低——**harness 是同样的结构、同样的偏低**（10 rad/s：twin 6.95、harness 6.17），两边现在同题。

## 实测（twin，200 步 × 3 种子 × 128 环境，`far_frac 0.25`，交付检查点）

| 自转 | 估计形式 | RL 命中率 | Δ≡0 命中率 | \|ω̂\| 均值（真值） |
|---|---|---|---|---|
| 静止 | 逐帧（修好） | **0.668** | **0.762** | 0.907（0） |
| 静止 | 逐拍（旧） | 0.543 | 0.643 | 1.828（0） |
| 5 rad/s | 逐帧 | 0.360 | 0.352 | 5.174（5） |
| 5 rad/s | 逐拍 | 0.372 | 0.386 | 6.525（5） |
| 10 rad/s | 逐帧 | 0.371 | 0.391 | 6.946（10） |
| 10 rad/s | 逐拍 | 0.398 | 0.398 | 11.244（10） |
| 20 rad/s | 逐帧 | 0.401 | 0.419 | 7.909（20） |
| 20 rad/s | 逐拍 | 0.375 | 0.384 | 17.784（20） |

对照（harness 侧同一 tracker、同一 yaw 噪声）：静止 \|ω̂\| 0.669、10 rad/s 6.165 —— 逐帧形式把两边拉到
同一个量级，逐拍形式的 twin（1.83 / 11.24）与 harness 相差 2.7× / 1.8×。

## 影响

* §22 Static 行（唯一超预算行）：twin 命中 0.543 → **0.668**，Δ≡0 0.643 → **0.762**；MuJoCo 列逐位未变
  （0.854 / 0.902），所以 gap 从 **−0.311 收窄到 −0.186**（预算 0.15，仍超）。
* 其余各行按同一次重跑：Translation −0.032、5 rad/s +0.013、10 rad/s +0.015、15 rad/s +0.005、
  20 rad/s −0.031、Spin+move −0.102、Spin reversal +0.019、PnP dropout +0.034、High latency +0.043、
  Low bullet speed −0.025 —— 自转四行的 |gap| 全部变小（10 rad/s 的 twin 0.398→0.371 对 MuJoCo 0.355，
  即"twin 更差"变成了几乎同题）。
* **剩下的 −0.186 分解**（都是实测，不是推断）：twin 基座 Δ≡0 0.762 对 harness baseline 0.902 差 0.140；
  同一策略的修正在 twin 里 −0.094、在 harness 里 −0.048，差 0.046。把半径 DR 关掉（0.762→0.765）、
  相机固定 30/34.5 Hz（基座 0.763 不变）、延迟收到 5–70 ms（0.762）都**不能**解释那 0.140，所以它不是
  这三条 DR 轴造成的；剩下的候选是 twin 的命中自判比独立裁判低约 0.045（ENGINE_DIFFERENCE 探针）以及
  harness 未建模的其余 twin 专属 DR 轴。**没有继续修就下结论说"引擎差异"是不诚实的**，这条留给下一轮：
  要么在修好的基座上重训（残差现在是对着坏基座学的，twin 里 −0.094 就是它的代价），要么继续做引擎同题化。
* 部署桥同一个缺陷 → 机器人上的基座提前量同样被放大 3–4 倍再砍半。`scripts/probe_lead_parity.py`
  之前"通过"是因为它比的是 twin 与 bridge 两个**同病相怜**的实现，没有拿 harness 当参照——这条已记在这里。
* **这是任务变更**：基座数值变了，旧检查点的残差是在旧基座上学的。检查点现在会把
  `ring_track_frame_dt` 一起写进 `task`（`train_recurrent_ppo.py` 用 `dataclasses.asdict(cfg)`），
  所以下一次训练的任务身份会自带这条；旧检查点没有 `task` 块，评测入口只警告不拒绝。

## 复现

```powershell
$PY = .venv-isaaclab\Scripts\python.exe

# 1) 逐帧 vs 逐拍的单元测试（含上面 table 的便宜协议 32 envs x 60 steps, seed 3）
$PY -m pytest -q tests/test_ring_track_rate.py

# 2) twin 与部署桥必须仍然是同一个 tracker（记录流回放）
$PY -m pytest -q tests/test_phase26_pnp_bridge.py

# 3) 重跑 §22 表 + 门禁（本文件 Table 1 的协议：200 步 x 3 种子 x 128 环境）
$PY scripts/sim2sim_acceptance_table.py --checkpoint checkpoints/best_actor.pt --onnx exports/actor.onnx `
    --base_lead ring_track --far_frac 0.25 --mujoco_seconds 6 --distance-mix `
    --out evaluation/reports/sim2sim_acceptance_best_actor.md
$PY scripts/check_sim2sim_gap.py
```

便宜的 A/B 探针（`_env`/`_drive` 就在 `tests/test_ring_track_rate.py` 里，可直接 import 复用）。
