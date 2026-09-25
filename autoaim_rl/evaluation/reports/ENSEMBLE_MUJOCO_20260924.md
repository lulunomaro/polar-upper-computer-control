# Ensembling the strong seeds in MuJoCo: the mean of good aims is a mediocre aim

The delivered recipe's seeds disagree in *which regime* they are strong:

| policy | MuJoCo static | 10 rad/s | 20 rad/s | twin hits/ep |
|---|---|---|---|---|
| delivered `v47_warmfire_s5` | **0.909** | 0.397 | 0.416 | 28.29 |
| `v54_delivered_s13` (new seed, gate 9/9) | 0.902 | 0.295 | 0.400 | 25.74 |
| `v46_warmfire_s7` (far specialist) | 0.000 | 0.233 | **0.431** | 27.74 |

So the obvious move was to ensemble them (`scripts/eval_ensemble_mujoco.py`, mean of the members'
hit-point corrections, majority trigger, one hidden state per member, 3 seeds x 6 s):

| combination | static | 10 rad/s | 20 rad/s |
|---|---|---|---|
| {s5, s13} | **0.921** | 0.344 | 0.328 |
| {s5, s13, s7} | 0.892 | **0.411** | **0.444** |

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

**2026-09-25 复测（评估侧四处修复之后）**：这一族结论里**一半要改**。绝对值全部变了——当时的 harness 还有三处内容级缺陷（非新帧清零前导、传感器在测相机看不见的板、把目标冻结在发射时刻）外加丢帧率与训练分布不一致（0% vs 2%）。**仍然成立**：warm4 的四个成员里有两个在独立引擎里是死的（`v46_s11`/`v47_s3` 三行 0.000），四臂均值因此被拖到 0.458/0.329/0.292（最好成员 0.909/0.397/0.416），所以"成员必须在真正要用的引擎里筛选"这条不变。**不再成立**："集成在每一行都低于最好成员"。筛选后的组合是分行权衡而非被支配——{s5,s13} 0.921/0.344/0.328（静止 +0.012，10/20 更差）、{s5,s13,s7} 0.892/0.411/0.444（静止 −0.017，10/20 更好 +0.014/+0.028）、六臂 0.909/0.435/0.417（静止持平、10 rad/s +0.038、20 rad/s 持平）。也就是说交付单臂的理由现在落在**抽样噪声（±0.03–0.08）与部署复杂度（多个 ONNX + 多数表决 + 路由）**上，而不是"集成一定更差"。
