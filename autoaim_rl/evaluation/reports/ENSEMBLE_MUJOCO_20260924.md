# Ensembling the strong seeds in MuJoCo: the mean of good aims is a mediocre aim

The delivered recipe's seeds disagree in *which regime* they are strong:

| policy | MuJoCo static | 10 rad/s | 20 rad/s | twin hits/ep |
|---|---|---|---|---|
| delivered `v47_warmfire_s5` | **0.722** | **0.537** | 0.439 | 28.29 |
| `v54_delivered_s13` (new seed, gate 9/9) | **0.736** | 0.434 | 0.423 | 25.74 |
| `v46_warmfire_s7` (far specialist) | 0.387 | 0.440 | **0.588** | 27.74 |

So the obvious move was to ensemble them (`scripts/eval_ensemble_mujoco.py`, mean of the members'
hit-point corrections, majority trigger, one hidden state per member, 3 seeds x 6 s):

| combination | static | 10 rad/s | 20 rad/s |
|---|---|---|---|
| {s5, s13} | 0.691 | 0.405 | **0.529** |
| {s5, s13, s7} | 0.591 | 0.425 | 0.502 |

## Reading

* **Mean-ensembling makes the strong rows worse.**  Both members aim *well* at static (0.722 / 0.736) and
  their mean is 0.691 -- the corrections point in slightly different directions, so averaging them
  produces a compromise aim that hits less than either.  The same happens at 10 rad/s (0.405 against
  0.537 / 0.434) and, with the far specialist added, at static (0.591 against 0.722 / 0.736 / 0.387).
* **It only helps where every member is weak.**  At 20 rad/s all three members sit at 0.42-0.59 and the
  mean of the two weaker ones lands at **0.529**, above both (0.439 / 0.423).  That is ordinary variance
  reduction: when no member has signal, averaging their noise wins.
* Therefore **the delivery stays a single artefact** (`checkpoints/best_actor.pt` =
  `v47_warmfire_s5`): it is the best or near-best on every MuJoCo row and the best in the twin, and no
  combination measured beats it on the rows that decide the delivery.

## If an ensemble is wanted later

The combination rule has to be a **selector**, not a mean: pick the member by measured target regime
(e.g. the smoothed |omega| the bridge already estimates -- s5 for static-to-moderate, s7 for fast spins),
which is the same deployment-side rule idea as `STATIC_GATE_20260924.md`.  The tooling is in place: the
bridge runs multi-member ensembles (`deployment/pnp_bridge.py`), and `eval_ensemble_mujoco.py` screens
any composition in the independent engine in one command.

## Reproduce

```bash
PY=.venv-isaaclab/Scripts/python.exe
$PY scripts/eval_ensemble_mujoco.py --onnx exports/actor.onnx exports/actor_v54_delivered_s13.onnx \
    --base_lead ring_track --out evaluation/reports/ensemble_s5_s13_mujoco.json
$PY scripts/eval_ensemble_mujoco.py --onnx exports/actor.onnx exports/actor_v54_delivered_s13.onnx \
    exports/actor_v46_warmfire_s7.onnx --base_lead ring_track \
    --out evaluation/reports/ensemble_s5_s13_s7_mujoco.json
```
