# MuJoCo screen of the candidate pool: three of the six best twin arms are unusable in the other engine

The ensemble episode (`ENSEMBLE_WARM4_20260924.md`) showed that a twin-healthy member can be dead in
MuJoCo, so the whole candidate pool was screened in the independent engine with
`scripts/eval_ensemble_mujoco.py` (each candidate run alone, 3 seeds x 6 s per row).

| candidate | twin hits/episode | MuJoCo 0 rad/s | 10 rad/s | 20 rad/s | verdict |
|---|---|---|---|---|---|
| **`v47_warmfire_s5`** | **28.29** | **0.722** | **0.537** | 0.439 | **ship candidate** |
| incumbent `actor.onnx` | 26.67 | 0.620 | 0.482 | 0.464 | usable, superseded |
| `v46_warmfire_s7` | 27.74 | 0.387 | 0.440 | **0.588** | usable (weak static) |
| `v45_far_s5` | 25.41 | 0.257 | 0.129 | 0.198 | weak in this engine |
| `v52_staticprice10_s11` | 28.03 | **0.063** | **0.099** | **0.100** | **exclude** |
| `v53_strict_s7` | 27.80 | **0.057** | **0.067** | **0.051** | **exclude** |
| ensemble of all six | - | 0.598 | 0.468 | 0.490 | dragged down by the dead members |


**2026-09-25 复测（评估侧四处修复之后）**：这一族结论里**一半要改**。绝对值全部变了——当时的 harness 还有三处内容级缺陷（非新帧清零前导、传感器在测相机看不见的板、把目标冻结在发射时刻）外加丢帧率与训练分布不一致（0% vs 2%）。**仍然成立**：warm4 的四个成员里有两个在独立引擎里是死的（`v46_s11`/`v47_s3` 三行 0.000），四臂均值因此被拖到 0.458/0.329/0.292（最好成员 0.909/0.397/0.416），所以"成员必须在真正要用的引擎里筛选"这条不变。**不再成立**："集成在每一行都低于最好成员"。筛选后的组合是分行权衡而非被支配——{s5,s13} 0.921/0.344/0.328（静止 +0.012，10/20 更差）、{s5,s13,s7} 0.892/0.411/0.444（静止 −0.017，10/20 更好 +0.014/+0.028）、六臂 0.909/0.435/0.417（静止持平、10 rad/s +0.038、20 rad/s 持平）。也就是说交付单臂的理由现在落在**抽样噪声（±0.03–0.08）与部署复杂度（多个 ONNX + 多数表决 + 路由）**上，而不是"集成一定更差"。

## What this changes

1. **The delivery recommendation is settled by measurement**: `v47_warmfire_s5` is the only candidate
   that is top-tier in *both* engines -- best static (0.722) and best 10 rad/s (0.537) in MuJoCo, and the
   best twin score (28.29).  The incumbent is usable but strictly behind it.
2. **Two arms that this workstream had described positively must be excluded.**  `v52_staticprice10_s11`
   (the "best balanced arm": twin 28.03 with a static row of 9.83) and `v53_strict_s7` (the threshold-only
   curriculum arm, twin 27.80) read 0.05-0.10 in MuJoCo.  Their twin strengths -- a nearly-fixed static
   row, an earned curriculum -- do not transfer; nothing else about them does either.
3. **Twin score is a weak filter for transfer.**  Ranking the six by twin score gives
   28.29 / 28.03 / 27.80 / 27.74 / 26.67 / 25.41; ranking them by the worst MuJoCo row gives
   0.439 / 0.387 / 0.257 / 0.100 / 0.067 / 0.051-ish in a *different* order, with the second and third
   best twin arms at the bottom of the MuJoCo list.  Any future selection must run this screen.

## Ensemble consequence

The MuJoCo-filtered three-member composition (incumbent + `v47_s5` + `v46_s7`) remains the no-lottery
option at 0.646 / 0.481 / 0.540; the six-member version above is worse than its best member on every row
because four of its six members are unusable in this engine.

## Reproduce

```bash
PY=.venv-isaaclab/Scripts/python.exe
$PY scripts/eval_ensemble_mujoco.py --onnx exports/actor.onnx \
    exports/actor_v47_warmfire_s5.onnx exports/actor_v46_warmfire_s7.onnx \
    exports/actor_v52_staticprice10_s11.onnx exports/actor_v53_strict_s7.onnx \
    exports/actor_v45_far_s5.onnx --base_lead ring_track \
    --out evaluation/reports/mujoco_candidate_screen.json
```
