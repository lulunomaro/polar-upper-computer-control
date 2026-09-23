 # Fire-channel transfer: measured logits in both engines (2026-09-23)
 
 > **更新（同夜稍后）**：这份报告里 MuJoCo 侧的数字是在**修复第三个 harness 缺陷之前**测的。`scripts/diag_obs_channels.py`
 > 随后发现 harness 把 `target_valid` 当成"量测还没太旧"（≈0.97）而训练契约是"这一拍有新帧"（≈0.33），
 > `confidence` 也是两套公式——这正是 logit 漂移的机制。修好后（`OBS_CONTRACT_FIX_20260923.md`）：
 > s7 的 MuJoCo 静态行 13/29 → **21/30（0.700）**、10 rad/s 8/22 → **16/31（0.516）**，
 > logit 中位数 +1.60/+0.03 → **+2.53/+0.88**；s11 则从"开 23-25 发全脱靶"变成
 > **只开 1-3 发**（正确契约下它的触发器几乎不开）。下面表格里的 MuJoCo 列仍然成立，
 > 但请以 `OBS_CONTRACT_FIX_20260923.md` 与最新 `FINAL_VERDICT.md` 为准。

`DELIVERY_NOTE_20260923.md` has carried "fire transfer is seed dependent (v38_s11 fires 0 shots in
MuJoCo)" as an open defect.  `scripts/diag_fire_logit.py` drives the **same ONNX** through both
engines and records every fire logit (twin: the exported actor inside `ChainVecEnv`, one hidden state
per environment; MuJoCo: the same session inside `run_scenario`, single-threaded so the numbers are
reproducible).

## Measured (6 s MuJoCo / 200 twin steps, spin 10 rad/s, base `ring_track`)

| arm | engine | n | mean | p05 | p50 | p95 | frac > 0 | shots | hits | hit rate |
|---|---|---|---|---|---|---|---|---|---|---|
| **s7 (delivered)** | twin | 1600 | +8.58 | +6.34 | +8.80 | +11.10 | 0.991 | - | - | - |
| **s7 (delivered)** | MuJoCo | 600 | +0.81 | −1.00 | **+0.03** | +4.81 | **0.500** | 22 | 8 | 0.364 |
| **s11** | twin | 1600 | +12.48 | +4.97 | +13.40 | +16.71 | 0.984 | - | - | - |
| **s11** | MuJoCo | 600 | +1.91 | −1.00 | +0.92 | +7.34 | 0.547 | **25** | **0** | **0.000** |

(Static rows in the log files next to this report; s7 static: twin mean +8.82, MuJoCo +1.65,
frac>0 0.79, 29 shots / 13 hits.)

## Two corrections to earlier claims

1. **s11 does not "fire 0 shots".**  It fires 23-25 shots per 6 s row and **misses all of them**.  The
   `learned_fire.hit_rate = 0.000` in the earlier verdict table was read as "the trigger does not
   transfer"; hits/shots is 0 either way, and no shots counter was printed next to it.  The delivery
   choice (s7, not s11) still stands -- s7 hits 8/22 and 13/29 where s11 hits 0/25 -- but the reason
   is *the aim/correction channel*, not the trigger.  The corrected wording is in `DELIVERY_NOTE`.
2. **The trigger is a coin flip in MuJoCo and saturated in the twin.**  In the twin the logit sits at
   +8.6 (P(fire) ~ 1); in MuJoCo the *same weights* sit at +0.03 (p50) with `frac>0 = 0.50`.  The
   learned trigger therefore is not a decision the policy makes consistently across engines -- it is
   a threshold sitting at the median of the other engine's observations.  That is also why the
   dropout row and the S11 case are so sensitive: any shift in the observation stream moves the whole
   fire channel.

## What this implies (next concrete steps)

* The fire head receives **no explicit gate state** in the observation; it decides "fire" from a
  stream whose per-channel statistics differ between engines.  The next diagnostic is a per-channel
  twin-vs-MuJoCo observation comparison (same scene, same policy) to find which channel carries the
  shift -- the rate/velocity channels and the age channel are the candidates.
* Deployment consequence (goal §24, safety layer): a marginal logit must not be the only thing
  standing between "fires" and "never fires".  A calibrated threshold plus hysteresis/freshness
  gating belongs in the deployment wrapper -- the training environment's own gate (fresh frame +
  3 deg + 0.1 s cooldown) is the behaviour that actually matters, and the learned logit should be
  validated against it in both engines before it is given the final say.

## Reproduce

```bash
PY=.venv-isaaclab/Scripts/python.exe
$PY scripts/diag_fire_logit.py --onnx exports/actor.onnx --base_lead ring_track
$PY scripts/diag_fire_logit.py --onnx exports/actor_v38_track_s11.onnx --base_lead ring_track
```
