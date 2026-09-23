# 验收对照表（scripts/eval_checkpoint.py 产物汇总）

| checkpoint | scenario | RL hit | RL hits/ep | Δ=0 hit | Δ=0 hits/ep | B ring | Z(Δ=0, always fire) | MuJoCo learned | MuJoCo forced | MuJoCo Δ=0 |
|---|---|---|---|---|---|---|---|---|---|---|
| best_actor_v9_s7 | spin_0_rad_s | 0.533 | 7.66 | 0.844 | 13.07 | 0.804 | 0.855 | - | - | - |
| best_actor_v9_s7 | spin_5_rad_s | 0.493 | 4.46 | 0.381 | 2.67 | 0.339 | 0.347 | - | - | - |
| best_actor_v9_s7 | spin_10_rad_s | 0.358 | 1.62 | 0.410 | 2.49 | 0.432 | 0.390 | - | - | - |
| best_actor_v9_s7 | spin_15_rad_s | 0.257 | 0.61 | 0.289 | 1.02 | 0.441 | 0.436 | - | - | - |
| best_actor_v9_s7 | spin_20_rad_s | 0.240 | 0.47 | 0.276 | 0.56 | 0.441 | 0.462 | - | - | - |

## 五场景合计（命中/回合，越大约好）

| checkpoint | RL | 同检查点 Δ≡0 | 结论 |
|---|---|---|---|
| best_actor_v9_s7 | 14.82 | 19.82 | RL 更差（头是净负贡献） |
