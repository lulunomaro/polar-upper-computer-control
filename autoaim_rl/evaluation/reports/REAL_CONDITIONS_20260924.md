# Scoring the policy under the real NUC's measured conditions (goal §23/§30 evidence from `origin/main`)

The `main` branch's 2026-09-23 near/fast rounds (`analysis/NEAR_FAST_20260923.md`, plus the per-round
frame CSVs it names) measure what the real machine actually does.  Those numbers are the first real-data
input this workstream has had, so they were turned into evaluation scenarios
(`scripts/eval_real_conditions.py`) and the candidate was re-scored under them.

## What the real logs measure

| quantity | real value | source |
|---|---|---|
| camera | 80 fps profile deployed (84.7 fps MP4 encode) | `sentry-rmcs/autaim/profiles/sentry_autoaim_cam.80fps.yaml` |
| exposure -> processed latency | **median 15.6 ms, p95 18.9 ms** | powered round, `near_fast_powered_frames.csv` |
| usable frames, powered round | **36 %** (608 of 1709 with output active) | same |
| usable frames, margin-20 round | **72 %** (1386 of 1925) | `near_fast_sync_v11_frames.csv` |
| loss-of-sight segments | **0.90-0.93 s**, four times in ~20 s | both rounds |
| yaw torque during those | saturated at 1.0-1.2 N.m, reference-vs-feedback error 0.18-0.34 rad | 100 Hz traces |
| reported cause | target leaving the camera FOV / edge rejection, *not* a detector miss | frame-by-frame JPEG + CSV |

## The policy under those conditions (candidate `v47_warmfire_s5`)

Strict protocol, 3 eval seeds x 128 envs x 200 steps, base `ring_track`:

| scenario | spin | hits/ep | hit rate | shots | recovery | valid rate |
|---|---|---|---|---|---|---|
| twin nominal | 0 | 9.70 | 0.681 | 13.2 | 0.028 s | 0.32 |
| twin nominal | 10 | 5.17 | 0.438 | 11.2 | 0.036 s | 0.31 |
| **measured camera + latency** (50 Hz, 15.6-18.9 ms) | 0 | **10.89** | 0.717 | 14.0 | 0.019 s | 0.44 |
| | 10 | **5.51** | 0.431 | 11.9 | 0.028 s | 0.43 |
| **measured usable rate 36 %** | 0 | 5.25 | 0.694 | 7.1 | 0.086 s | 0.10 |
| | 10 | 1.98 | 0.381 | 4.5 | 0.106 s | 0.10 |
| measured usable rate 72 % | 0 | 8.08 | 0.704 | 10.7 | 0.042 s | 0.21 |
| | 10 | 3.54 | 0.417 | 7.9 | 0.053 s | 0.21 |
| **0.9 s blind every 5 s** (the logged pattern) | 0 | 5.09 | 0.633 | 7.5 | 0.028 s | 0.17 |
| | 10 | 2.81 | 0.416 | 6.4 | 0.036 s | 0.17 |
| 0.9 s blind + 30 % extra dropout | 0 | 4.01 | 0.645 | 5.9 | 0.044 s | 0.11 |
| | 10 | 1.77 | 0.369 | 4.4 | 0.055 s | 0.11 |

## Reading it

1. **The real latency and cadence are easier than training.**  A 50 Hz camera with the measured 15.6-18.9 ms
   latency *improves* the score (10.89 / 5.51 hits per episode against 9.70 / 5.17) -- the twin trained at
   24-45 Hz with 5-120 ms latency, so the deployed profile is inside the envelope.  Latency is not the
   real machine's risk.
2. **The real usable rate costs opportunities, not accuracy.**  At 36 % usable frames the hit *rate* is
   0.694 / 0.381 (nominal 0.681 / 0.438) while shots fall from 13.2/11.2 to 7.1/4.5.  The policy keeps
   aiming correctly; the fire gate simply has fewer fresh frames inside its 3 deg window.  Halving the
   score here means halving the chances, not losing the aim.
3. **The one genuinely out-of-distribution feature is survived.**  The 0.9 s blind spells are ~8x longer
   than anything in training (bursts are 1-5 frames = 33-167 ms), and the hit rate holds at 0.633 / 0.416
   with a reacquisition time of 28-36 ms and no instability; adding a 30 % dropout on top still leaves
   0.645 / 0.369.
4. **So the real bottleneck is seeing the target, not the policy.**  The logs themselves attribute the
   loss of lock to the target leaving the field of view and to edge rejection; the policy's degradation
   under those exact conditions is graceful and recoverable.  Fixing the near-range lock is a
   camera/mount/mechanics question (or a wider FOV), not a policy question -- which is what the main
   branch's own analysis concluded independently.

## Limits

* The 80 fps camera cannot be expressed in integer 100 Hz control steps, so the scenario uses 50 Hz (the
  closest exact cadence); the real 80 fps would give the policy *more* frames, i.e. this is conservative.
* The logs do not contain a PnP measurement stream this twin can replay directly (they are frame-level
  diagnostics: detections, rejection reasons, timing), so the mapping is by *distribution* -- valid rate,
  latency, outage pattern -- not measurement-by-measurement.  For that, `scripts/calibrate_dr_from_log.py`
  is ready and wants `frame`/`shot`/`cmd` rows from the NUC's recorder.
* Torque saturation and the 0.18-0.34 rad reference error are a *plant* property; the twin's gimbal DR
  covers bandwidth 0.6-4 Hz and acceleration 60-200 rad/s^2, whose mapping to those numbers needs the
  bench data of §12.

## Reproduce

```bash
PY=.venv-isaaclab/Scripts/python.exe
$PY scripts/eval_real_conditions.py --checkpoint checkpoints/best_actor_v47_warmfire_s5.pt \
    --base_lead ring_track --out evaluation/reports/real_conditions_v47_s5.json
# the log source itself (read-only, no checkout)
git show origin/main:analysis/NEAR_FAST_20260923.md | head -n 200
```

## 后续（2026-09-24 晚）：36% 主要是**边缘带配置**造成的，不是机器能力

本文件的 36% 有效帧来自 20 px 边缘带的加电轮。当晚归档的 10 px 基线短录（`autoaim_20260924_10px_kp18_22/`）
实测**有效 82% / 丢检 17.9%**，归档 README 记明"10 px 边缘带基本消除了先前的误拒绝"。

因此：**36% 不能被当作常态条件**去设计训练分布。对齐后的建议区间（中心 ~18%、尾部 ~64%）写在
`docs/RETRAIN_PLAN_20260924.md` §1b。本文件的压测表仍然有效——它测的是"边缘带过严时会发生什么"，
而那正是尾部的依据。
