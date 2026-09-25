# The static gate: the cheapest measured gain left (up to +2.1 hits per episode)

Every arm in this workstream loses to its own Δ≡0 reference on a **stationary** target and beats it from
5 rad/s up, i.e. the learned correction is pure noise exactly where the analytic base is already exact.
`scripts/eval_static_gate.py` measures the upper bound of the obvious hybrid: keep the learned trigger,
but drop the hit-point correction while the target is not rotating.

## Main table (candidate `v47_warmfire_s5`, strict protocol, 3 seeds)

| spin (rad/s) | policy | Δ≡0 | gated (< 1 rad/s) |
|---|---|---|---|
| 0 | 9.70 | 10.45 | **10.45** |
| 5 | 4.48 | 3.96 | 4.48 |
| 10 | 5.17 | 4.52 | 5.17 |
| 15 | 4.72 | 4.36 | 4.72 |
| 20 | 4.22 | 3.94 | 4.22 |
| **total** | **28.29** | 27.23 | **29.03** |

The same gate on the *incumbent*: 26.67 -> **28.78** (+2.11 hits/episode), because the incumbent's static
row is the weaker one (8.33 against 10.45).

## Where the crossover is (candidate, low-spin band)

| spin | policy | Δ≡0 | gate 0.5 | gate 1.0 | gate 2.0 |
|---|---|---|---|---|---|
| 0.5 | 8.97 | 9.89 | 8.97 | **9.89** | 9.89 |
| 1.0 | 8.21 | 8.72 | 8.21 | 8.21 | **8.72** |
| 2.0 | 6.95 | 6.39 | 6.95 | 6.95 | 6.95 |
| 3.0 | 5.48 | 4.68 | 5.48 | 5.48 | 5.48 |
| **total** | 29.61 | 29.68 | 29.61 | **30.53** | 31.04 |

The base wins up to ~1 rad/s and the policy wins from 2 rad/s up, so a threshold in the 1-1.5 rad/s
region captures both regimes; the exact value matters only for targets that hover near it, which in a
match are rare (near-stationary or spinning fast, not slowly drifting).

 ## Measured with the *estimated* ω (the version a robot could run): a wash, so not adopted
 
 The upper bound above gates on the simulator's spin.  The deployment has to gate on an estimate, and
 both the harness (`--static_gate_omega`, its own smoothed dphase/dt) and the bridge
 (`PnpBridge(static_gate_omega=...)`, the same smoothed estimate it uses for its ring_track lead) now
 implement that.  Measured on the candidate, MuJoCo, 3 seeds x 6 s:
 
 | spin | no gate | gate 1.5 | delta |
 |---|---|---|---|
 | 0 | 0.722 (spread 0.069) | 0.727 (0.036) | +0.005 |
 | 10 | 0.537 (spread 0.301) | 0.501 | -0.036 |
 | 20 | 0.439 (0.086) | 0.464 (0.109) | +0.025 |
 
 Every row moves by less than its own seed spread, and the 10 rad/s row is the noisiest in the suite.
 So **the gate is not adopted**: the twin-side prize (+0.74 on the candidate, +2.11 on the incumbent) is
 real but it is paid for with a *truth* ω, and the estimate is not good enough to collect it.  The glitch
 mode is visible in the code path -- the ring phase is derived from the measured plate normal, so a
 single mis-associated plate can drop the estimate below the threshold mid-spin and silently switch the
 aim to the base.
 
 The follow-up this justifies is a proper **rotation-rate estimator** (windowed phase fit with outlier
 rejection, the same construction the tracker needs anyway), not a lower threshold.
 
 ## That estimator now exists, and it removes the regression
 
 `common/estimators.py::RotationRateEstimator` keeps a short window of (t, phase) samples, unwraps the
 phase, fits the slope and re-fits after dropping residuals beyond 3*MAD -- one mis-associated plate no
 longer flips the estimate (`tests/test_estimators.py` pins exactly that case).  Both the harness and the
 bridge use it for the gate only: the *lead* keeps the environment's own smoothed dphase/dt, because the
 actor was trained against that base.
 
 MuJoCo, candidate `v47_warmfire_s5`, 3 seeds x 6 s:
 
 | spin | no gate | gate 1.5, naive estimate | gate 1.5, robust estimate |
 |---|---|---|---|
 | 0 | 0.722 (spread 0.069) | 0.727 (0.036) | **0.731 (0.019)** |
 | 10 | 0.537 (spread 0.301) | 0.501 | 0.530 (0.250) |
 | 20 | 0.439 (spread 0.086) | 0.464 (0.109) | **0.464 (0.024)** |
 
 The spin-row regression is gone (-0.036 -> -0.007, inside the seed spread) and the spread itself drops
 on the rows where the gate fires.  Two honest caveats:
 
 * the MuJoCo headroom is small because in *that* engine the correction already helps at static
   (policy 0.722 against its own base 0.652), whereas the twin has the policy *below* its base at static
   (9.70 vs 10.45 hits/episode).  The twin's static liability is engine-specific, so the +0.74/+2.11
   prize does not transfer as a whole;
 * the gain that does remain is small and inside the row noise, so the gate stays **off by default** --
   it is now a *safe* option (no measured downside, smaller spread) to be switched on and validated in
   goal §27 shadow mode on the robot, where the ω estimate is the real one.
 
 ## The oracle gate in the *independent* engine: no prize to chase

The twin-side prize assumes the engine that punishes the correction at static is the real one.  The
harness now exposes the same oracle gate on the simulator's true rate
(`sim2sim_mujoco/sim2sim_eval.py --static_gate_omega_truth`, function argument
`static_gate_omega_truth`), so the claim is testable engine-to-engine.  Candidate `v47_warmfire_s5`,
MuJoCo, seeds 0/1/2 x 6 s, ONNX `exports/actor.onnx`, `--base_lead ring_track`:

| spin | no gate (mean, spread) | truth gate 1.5 | per-seed truth gate |
|---|---|---|---|
| 0 | 0.722 (0.069) | **0.706** | 0.750 / 0.700 / 0.667 |
| 10 | 0.537 (0.301) | **0.537** | 0.405 / 0.706 / 0.500 |
| 20 | 0.439 (0.086) | **0.439** | 0.476 / 0.450 / 0.390 |

An oracle gate that knows the true ring rate buys **nothing** in the independent engine: the static row
loses 0.016 and the two spin rows are identical to three decimals.  This is the same conclusion the
estimated gate reached, now with the estimate removed as an explanation: the twin's static liability
(policy below its own Delta=0 base at 0 rad/s) is **an artefact of the twin**, because in MuJoCo the
correction already helps at static (0.722 against its own base 0.652).  Interpreting the twin prize
(+0.74 candidate / +2.11 incumbent) as "a tracker channel is worth real money" would have been a
twin-only inference, so the observation-channel work that the regime selector motivated is *not*
justified by this engine comparison on its own; it is still justified by the observability measurement
itself (omega is not in the 21-number contract at any true spin).

## Deployment requirement and honest limits

* The gate needs an **ω estimate on the robot**.  `deployment/pnp_bridge.py` already fits a smoothed ω
  from consecutive PnP frames for its `ring_track` lead, so the same number is available; the harness
  has an equivalent estimate in its tracker.
* This experiment gates on the *simulator's* spin, so it is an **upper bound**, not a deployable
  measurement.  The deployment version must gate on the estimate, and its noise near the threshold is
  the thing to measure next.
* It changes the closed loop the actor was trained in, so it is a *deployment rule* (like the fire
  gate), not a policy change: `stale_hold_s` from goal §24 and this gate belong in the same wrapper and
  should be validated together on the robot in shadow mode.

 ## Two ways to fix it that did *not* work (both measured)
 
 1. **Train more slow-band environments** (`--static_frac 0.25`; v37 alone looked fine, v39's combination
    failed).  v50 applied it to the current best recipe, on the same seeds:
 
    | arm | spin 0 | 5 | 10 | 15 | 20 | total hits/episode |
    |---|---|---|---|---|---|---|
    | candidate `v47_warmfire_s5` | 9.70 | 4.48 | 5.17 | 4.72 | 4.22 | 28.29 |
    | v50_s7 (`--static_frac`) | 5.87 | 2.32 | 2.79 | 2.66 | 2.35 | **15.99** |
    | v50_s11 (`--static_frac`) | 7.43 | 3.72 | 3.90 | 3.24 | 3.28 | **21.57** |
 
    Both seeds land far below the candidate *and* their static row is worse than the unmodified recipe's
    -- the lever changes the data distribution, but the pathology is "the correction is worthless when
    the target does not move", which more slow environments do not teach.
 
 2. **A regime-specific price** (`--static_correction_penalty`, `-w*|delta|^2` charged only while the
    target is not spinning) is implemented and tested (3 tests), and `v51` measures it on the same two
    seeds.  That is the lever this report expects to work: it prices the pathology directly instead of
    re-weighting the data.
 
 ## The diagnostic that explains all three failures: the head is regime-*blind*
 
 Instrumented rollouts (128 envs x 200 steps, base `ring_track`) log the correction magnitude the policy
 actually commands:
 
 | arm | mean |delta| at 0 rad/s | at 10 rad/s | static hits/episode | 10 rad/s hits/episode |
 |---|---|---|---|---|
 | candidate `v47_warmfire_s5` | 0.159 | 0.158 | 9.44 | 5.27 |
 | `v51` (price 1.0) | 0.156 | 0.157 | 7.85 | 5.42 |
 
 The correction is the *same size* whether the target spins or not, and a price of w=1.0 does not move it
 at all: with `reward_scale = 0.05`, `w=1.0` accumulates to ~4 % of an episode's hit reward, so the
 policy never feels it.  That is why the soft lever failed; a price that bites has to be an order of
 magnitude larger, which is what `v52` (`--static_correction_penalty 10.0`, ~40 % of the hit reward, on
 static environments only) tests.  If *that* does not move the static row either, the honest conclusion
 is that the correction regime cannot be learned from this observation within this reward design, and the
 deployment gate (now safe thanks to the robust estimator) is the only mitigation worth shipping.
 
 ## Verdict on the training-side levers: none of them works, and the reason is structural
 
 `v52` (price 10.0, ~40 % of the hit reward on static environments) is the last one, measured on seed 7:
 
 | arm | static | 5 | 10 | 15 | 20 | total | head |
 |---|---|---|---|---|---|---|---|
 | candidate `v47_warmfire_s5` | 9.70 | 4.48 | 5.17 | 4.72 | 4.22 | **28.29** | +1.06 |
 | `v46_s7` (no price) | 8.47 | 4.84 | 5.23 | 4.80 | 4.40 | 27.74 | +0.51 |
 | `v51_s7` (price 1.0) | 8.09 | 4.91 | 5.27 | 4.54 | 4.11 | 26.92 | -0.31 |
 | `v52_s7` (price 10.0) | **8.76** | 4.34 | 4.76 | 4.34 | 3.92 | 26.12 | -1.11 |
 
 The strong price buys +0.29 on the static row and pays 1.62 across the spinning rows.  It has to: the
 head is regime-blind (mean |delta| 0.159 at 0 rad/s versus 0.158 at 10 rad/s, and the observation carries
 no explicit ω), so "make the correction cheaper on static environments" can only shrink the one shared
 output scale -- there is no regime-specific knob inside the network to turn.
 
 ### Correction (same day): the strong price *does* move the static row on one of two seeds
 
 `v52`'s second seed is the best balanced arm measured so far:
 
 | arm | static | 5 | 10 | 15 | 20 | total | head |
 |---|---|---|---|---|---|---|---|
 | candidate `v47_warmfire_s5` | 9.70 | 4.48 | 5.17 | 4.72 | 4.22 | 28.29 | +1.06 |
 | `v52_s11` (price 10.0) | **9.83** | 4.41 | 5.07 | 4.55 | 4.17 | **28.03** | +0.80 |
 | `v52_s7` (price 10.0) | 8.76 | 4.34 | 4.76 | 4.34 | 3.92 | 26.12 | -1.11 |
 
 So the honest statement is *seed-dependent*, not structural: with the same price, seed 11 lands at 28.03
 with a static row within 0.6 hits of its Δ≡0 reference, while seed 7 lands at 26.12.  The mechanism is
 **not** learned regime awareness -- instrumented rollouts show v52_s11 is still regime-blind
 (mean |delta| 0.120 at 0 rad/s versus 0.124 at 10 rad/s) but shrinks the correction ~25 % overall
 (0.120/0.124 against the candidate's 0.159/0.158), and that smaller, better-calibrated correction happens
 to help on one seed and hurt on the other.
 
 Practical reading: a price of 10.0 is a *coin flip* that sometimes buys a balanced arm and sometimes costs
 2 hits; the unmodified recipe (candidate) has the higher median and the higher ceiling.  Both are cheap
 to retrain, so the price is worth keeping in the toolbox and worth two more seeds if a balanced arm is
 ever needed.
 
 ## Reproduce

```bash
PY=.venv-isaaclab/Scripts/python.exe
$PY scripts/eval_static_gate.py --checkpoint checkpoints/best_actor_v47_warmfire_s5.pt \
    --base_lead ring_track --out evaluation/reports/static_gate_v47_s5.json
$PY scripts/eval_static_gate.py --checkpoint checkpoints/best_actor_v47_warmfire_s5.pt \
    --base_lead ring_track --spins 0.5 1.0 2.0 3.0 --out evaluation/reports/static_gate_v47_lowspin.json
```

## 2026-09-26：在独立引擎里复核，并接进部署链

上面那次是在 twin 里、用真值 ω 估价的。这次在**独立引擎**（`simsim_mujoco/sim2sim_eval.py` 的
`static_gate_omega`，估计量是 `common/estimators.RotationRateEstimator` 的鲁棒 LSQ）上重做，
4 种子 × 4 距离 × 6 s，交付臂 `best_actor.pt`：

| 自转 | 关闭（历史） | **开启 0.5 rad/s** | 差 | 解析基座（参考） |
|---|---|---|---|---|
| 0 | 0.868 | **0.903** | **+0.035** | 0.901 |
| 5 | 0.360 | **0.365** | +0.004 | — |
| 10 | 0.351 | **0.386** | +0.035 | — |
| 20 | 0.412 | **0.446** | +0.034 | — |

**每一行都变好**，而且静止行开门的 0.903 与解析基座 0.901 相等——即"静止行的学习修正是纯噪声"这条
结论在独立引擎里也成立。两种子那次看到的"5 rad/s 掉 0.044"是噪声（四种子复核只剩 +0.004）。

**接线（此前是空的）**：`static_gate_omega` 一直只是桥的构造参数——节点用 `onnx_path` 单独构造它、
`configs/deployment.yaml` 没有这个键、`sim2real/autoaim_tuning.py` 没有这个字段。现在：

* 配置：`regime.static_gate_omega_rad_s: 0.5`（0 = 关闭；注释里带上面这张表的实测数字）；
* 节点：`TwinAutoAimNode.__init__` 读 `cfg["regime"]` 并传给桥，ready 日志会打印取值；
* 现场调参：`FieldTuning.static_gate_omega_rad_s`（默认与配置一致，`LIMITS` 卡 0–3 rad/s——
  阈值再高就会把真实慢自转也当成静止）；
* 测试：`tests/test_deployment_regime_gate.py`（配置有值且可用、现场调参默认与配置一致、节点确实传参），
  机制本身的测试仍在 `tests/test_phase26_pnp_bridge.py::StaticGateBridgeTest`。

**口径提醒**：§22 验收表的**两列都还没开**这条规则（twin 侧没有对应开关），所以表里的数字是"纯策略"，
真机跑的是"策略 + 本规则"。把 twin 也加上同一规则（用同样的鲁棒估计量）属于重训项。

## 2026-09-26 再补：门的"输入"该怎么算（估计量 + 驻留）——**量了，但判决不了**

部署侧的门读 `RotationRateEstimator`。`evaluation/reports/rate_channel_options.json`（逐帧对真值）显示：
它在静止区**准**（p50 0.14 rad/s → 门有效），但在自转区**折叠**（p50 **5.1 / 10.1 / 19.9** rad/s at 5/10/20）——
所以自转区它基本是噪声、门大多敞开，这正是"自转行几乎无变化"的原因。更好的通道是带板 ID 的
`IdPhaseEstimator`（同表 p50 0.16、p90 ≤ 2.14）。合成环上机制一致：plain p50 误差 **5.998 / 18.85 / 21.99**、
id **0.000**（`tests/test_estimators.py` 两条新测试钉住，此前 `IdPhaseEstimator` **没有测试**）。

**但换估计量并没有换来更好的门**：独立引擎、3 种子、gate 0.5 rad/s 下
naive 0.902/0.348/0.381/0.458、id 0.902/0.365/0.386/**0.409**（spin 0/5/10/20）——20 rad/s 上 id 反而低 0.049 ✗，
因为它**太准**：反转瞬间真速率确实过零，门就把修正关掉，而修正恰在反转过渡有用。加"驻留"（连续 0.2 s 低于阈值
才关）本意是修这个，但 2 种子重跑显示**估计量/驻留的差别落在种子噪声里**（同格 2 种子读出 0.294 vs 0.348 ✗），
在这个协议下**无法判决**。

**结论（诚实）**：已启用/交付的配置**保持不变**（naive、无驻留）——它的静止收益（+0.035，3 种子、两引擎一致）
远大于噪声；"换估计量 + 加驻留"需要一次**配对多种子**（≥8 种子/格）的专门测量才能判。工具已就位：
`simsim_mujoco/sim2sim_eval.py --gate_estimator {naive,id} --gate_dwell_s`（默认=现状，逐位不变），
协议写进 `scored_with`。

## 2026-09-26 三补：配对测量，门改读带板 ID 的通道（**正确性修复**，不是涨分）

**配对设计**（同样的种子与距离跑两臂，配对差分的噪声远小于绝对值噪声）：6 种子 × 4 距离 × 6 s，
产物 `evaluation/reports/static_gate_pairing.json`。

| 行 | shipped − 无门 | id+dwell − 无门 | id+dwell − shipped |
|---|---|---|---|
| 0 | +0.023 ± 0.016 (t=1.4) | +0.020 ± 0.016 (t=1.3) | −0.002 ± 0.001 |
| 5 | −0.005 ± 0.027 | **0.000 ± 0.000** | +0.005 ± 0.027 |
| 10 | +0.026 ± 0.028 | **0.000 ± 0.000** | −0.026 ± 0.028 |
| 20 | +0.043 ± 0.033 | **0.000 ± 0.000** | −0.043 ± 0.033 |

读法（三条都要说）：

* **门的静止收益在本协议下仍然不显著**（+0.023 ± 0.016，t=1.4）；要判到 2σ 需要约两倍样本（≈48 配对）。
* **`id`+dwell 在自转四行精确 0.000** —— 门根本不关 ✓，正是规则字面（"目标**不**在自转时才丢修正"）；
  而现用的 naive 在自转行**也关** ✗（它的估计量折叠到 ~0 rad/s），即**已交付的实现没有执行规则写的那件事**，
  只是恰好让 10/20 rad/s 涨了 0.026/0.043（t≈1，不显著）。
* 所以这次切换定位为**正确性修复**（部署行为与文档规则一致），不宣称性能提升——差别在噪声里。

**已接线**：`PlateSample.armor_id`（`selected_sample` 本来就算出 `index`，只是没往下传 ✗）、
桥的 `gate_estimator` / `gate_dwell_s`（默认=旧行为，逐位不变）、`configs/deployment.yaml` 的 `regime`
改为 `gate_estimator: id` + `gate_dwell_s: 0.2`、节点转发；`tests/test_deployment_regime_gate.py` 新增三条
（配置带这两个键、节点确实转发、行为测试：20 rad/s 保住修正 / 静止在 dwell 后丢掉修正）。
