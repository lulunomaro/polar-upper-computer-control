# The seed lottery: what every single-seed number in this workstream is worth

Written 2026-09-24 after the far-bucket arm produced 28.40 / 8.41 / 23.86 hits per episode on three
seeds of the *same* recipe.  This is the honest frame for reading the delivery tables: the recipe is
not the whole story, the seed is a large part of it.

## Same recipe, different seeds (strict protocol, delivered distribution, base `ring_track`)

| recipe | seed | hits/episode | head contribution | notes |
|---|---|---|---|---|
| `v38` (delivered recipe) | 7 | **26.67** | -0.54 | the incumbent |
| `v38` | 11 | (twin fine) | | fires zero shots in MuJoCo |
| `v44` = v38 + far bucket | 7 | **28.40** | +1.19 | goal-23 gate 9/9 (far -20.8 %) |
| `v44` | 11 | **8.41** | | dead run |
 | `v45` = v44, other seeds | 3 | **23.86** | -3.35 | goal-23 gate 8/9 (far **-57.2 %**) |
 | `v45` | 5 | **25.41** | -1.80 | goal-23 gate **9/9** (far -32.5 %) |
| `v43` = v38 recipe + ring_track motion | 7 | 8.39 | -2.01 | weak |
| `v43` | 11 | 2.32 | | dead run |

Two consequences:

1. **The far-bucket fix is not structural.**  It rides on the good seed: `v44_s7` passes the gate 9/9
   with the far axis at -20.8 %, while `v45_s3` (same recipe, different seed) fails it at -57.2 % --
   worse than the incumbent's -38.7 %.  "Far bucket fixes far range" is therefore *not* a claim this
   data supports; "far bucket fixed it once, in the best of three seeds" is.
 2. **A single-seed best is a winner's-curse reading.**  The far recipe's four seeds are
    28.40 / 25.41 / 23.86 / 8.41 (median 24.64) against the incumbent's 26.67, so the *median* seed is
    still worse than the incumbent even though the best is better.
 
    What the far bucket does improve is the *gate*: of the three seeds that produced a live policy,
    **two pass 9/9** (far -20.8 % and -32.5 %) against the incumbent's 8/9 (-38.7 %).  That is a real
    but partial improvement -- far range is a coin flip that now lands the right way more often, not a
    solved axis -- and it is the honest way to describe v44/v45 in any delivery note.

## What predicts a weak run (54 runs on disk, 36 with a strict eval)

Every run JSON records the pre-training sweep.  Its static row says whether the freshly initialised
policy fires at all:

| pre-training trigger | runs | mean strict hits/episode | median | best |
|---|---|---|---|---|
| open (before > 0.05) | 26 | **23.25** | 24.68 | 28.40 |
| closed (before = 0) | 32 | **18.27** | 22.72 | 27.11 |

A closed trigger at initialisation is a ~5-hit-per-episode risk factor.  It is not fate --
`v38_track_s11` starts closed and still reaches 27.11 -- but it is the only pre-training signal in the
data that separates the weak tail at all; the training reward does not (all runs look alike).

## What is being done about it

* `--health_check` (default on, added today) measures the delta=0 reference on the same base after
  every run, writes `health.{policy_hits_per_episode,base_hits_per_episode,ratio,collapse_suspected}`
  into the run JSON and prints a loud line; `--abort_on_collapse` exits 3 so a queue can drop a dead
  seed instead of shipping it.
* `v46` (queued, seeds 7 and 11 -- the same seeds v44 used) trains the same recipe with
  `--init_fire_logit 1.5`, i.e. a trigger that is open from the first step.  It is a paired test of
  whether the warm trigger removes the weak tail or just moves it.
* Until a recipe shows a *median* improvement over the incumbent, the delivery stays `v38_s7` and the
  candidates are reported with their full seed spread, as in this file.

## Reproduce

```bash
PY=.venv-isaaclab/Scripts/python.exe
# per-seed strict evals
for s in 7 11; do $PY scripts/eval_checkpoint.py --checkpoint checkpoints/best_actor_v44_far_s$s.pt \
    --base_lead ring_track --skip_mujoco --out evaluation/reports/eval_v44_far_s$s.json; done
# the pre-training trigger signal (reads every run JSON on disk)
$PY - <<'EOF'
import json, glob, os
for p in sorted(glob.glob('evaluation/reports/rl_train_*.json')):
    d = json.load(open(p, encoding='utf8'))
    before = (d.get('scenarios_before_training') or {}).get('spin_0_rad_s')
    if before:
        print(f"{os.path.basename(p)[9:-5]:32s} before={before['hit_rate']:.3f}")
EOF
```
