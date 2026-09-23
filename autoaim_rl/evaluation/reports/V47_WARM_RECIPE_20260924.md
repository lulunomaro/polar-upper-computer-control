# The warm-trigger recipe over four seeds: bounded downside, 3 of 4 gates passed

`v46`/`v47` are the far-bucket recipe with `--init_fire_logit 1.5` (the trigger is open from the first
step).  Four seeds have now been trained and evaluated with the strict protocol on the incumbent's own
distribution, and the same four seeds exist in the cold variant (`v44`/`v45`), so this is a paired
comparison over the whole set rather than one lucky pair.

| seed | **warm (v46/v47)** | cold (v44/v45) | warm gate (far axis) |
|---|---|---|---|
| 5 | **28.29** (head +1.08) | 25.41 | 9/9, -19.9 % |
| 7 | 27.74 (head +0.53) | 28.40 | 9/9, -15.5 % |
| 11 | **25.18** | **8.41 (dead)** | 9/9, -24.9 % |
| 3 | 23.16 (head -4.05) | 23.86 | 8/9, -46.3 % |
| **mean / median / min / spread** | **26.09 / 26.46 / 23.16 / 5.13** | 21.52 / 24.64 / **8.41** / 19.99 | 3 of 4 pass |

(The incumbent, for reference: 26.67 hits/episode, gate 8/9 with the far axis at -38.7 %, and its own
sibling seed is dead in MuJoCo.)

## What the warm trigger did and did not do

* **It removed the catastrophic tail.**  The worst warm seed keeps 23.16 hits/episode where the worst
  cold seed kept 8.41 -- and that cold run was the third collapsed seed in this workstream.  The warm
  recipe produced **zero dead runs in four attempts**.
* **It did not raise the median much** (26.46 vs 24.64) and it did not help seeds that were merely
  mediocre: seed 3 went 23.86 -> 23.16, i.e. flat.  The gain is concentrated exactly where the risk
  was.
* **The far axis is still seed-dependent**: three of four warm seeds pass the goal-23 gate with the
  far axis between -15.5 % and -24.9 %, the fourth misses at -46.3 % (its cold counterpart missed at
  -57.2 %).  Far range remains "usually fixed, occasionally not".

## Best single candidate now

`v47_warmfire_s5`: **28.29 hits/episode** on the incumbent's distribution (head +1.08, i.e. the
correction earns its keep), gate **9/9** with the far axis at **-19.9 %**, and -- the reason it can be
trusted more than the earlier best-of-seed picks -- its three siblings are all alive (25.18 / 27.74 /
23.16).

Two candidates are ready for a delivery decision, both exported and fully evaluated:

| candidate | plain-distribution hits/ep | far axis | notes |
|---|---|---|---|
| `v47_warmfire_s5` | **28.29** | -19.9 % | best score; head +1.08 |
| `v46_warmfire_s7` | 27.74 | **-15.5 %** | best far number; full `final_verdict.py` bundle already run |
| incumbent `v38_s7` | 26.67 | -38.7 % (8/9) | sibling seed dead in MuJoCo |

## The health check earned its place

The in-run health numbers (27.40 / 25.77 / 22.71 / 28.39 hits per episode against a 26.41 reference
measured inside each run) track the independent strict evals (27.74 / 25.18 / 23.16 / 28.29) to within
0.6 hits on every seed -- a cheap, in-training proxy that would have flagged all three historical
collapses.

## Reproduce

```bash
PY=.venv-isaaclab/Scripts/python.exe
for s in 3 5; do
  $PY scripts/eval_checkpoint.py --checkpoint checkpoints/best_actor_v47_warmfire_s$s.pt \
      --base_lead ring_track --skip_mujoco --out evaluation/reports/eval_v47_warmfire_s$s.json
  $PY scripts/make_reports.py --checkpoint checkpoints/best_actor_v47_warmfire_s$s.pt \
      --base_lead ring_track --far_frac 0.25 && $PY scripts/check_ood_budget.py
done
```
