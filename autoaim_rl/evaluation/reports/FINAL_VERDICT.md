# FINAL VERDICT -- best_actor_v24_dist_s7

checkpoint `checkpoints\best_actor_v24_dist_s7.pt`, onnx `exports\actor_v24_dist_s7.onnx`, base_lead `ring`, distance buckets 0.2/0.2.

## 1. Goal 19 / 22 comparison (3 eval seeds x 128 envs x 200 steps)
```
scenario              A      B      Z      E  policy  pol_d0  hits/ep(RL) hits/ep(d0) hits/ep(E)
spin_0_rad_s      0.760  0.777  0.777  0.613   0.457   0.613         6.75        8.96       8.96
spin_5_rad_s      0.318  0.330  0.330  0.361   0.409   0.361         4.45        3.46       3.46
spin_10_rad_s     0.314  0.350  0.350  0.362   0.407   0.362         4.51        3.76       3.76
spin_15_rad_s     0.335  0.401  0.401  0.378   0.408   0.378         4.20        3.67       3.67
spin_20_rad_s     0.391  0.429  0.429  0.359   0.385   0.359         3.68        3.41       3.41
mujoco           learned  forced     d0
spin_0_rad_s       0.500   0.500  0.458
spin_10_rad_s      0.417   0.417  0.435
spin_20_rad_s      0.545   0.545  0.455
[eval] wrote evaluation\reports\eval_best_actor_v24_dist_s7.json
```

## 2. Privileged-aim ceiling (analysis only)
```
scenario           oracle oracle h/ep       B       E  policy
spin_0_rad_s        0.698        9.85   0.699   0.699   0.559
spin_5_rad_s        0.478        3.74   0.373   0.373   0.425
spin_10_rad_s       0.399        3.89   0.410   0.410   0.449
spin_15_rad_s       0.391        3.52   0.423   0.423   0.435
spin_20_rad_s       0.373        3.11   0.391   0.391   0.408
[oracle] wrote evaluation\reports\oracle_best_actor_v24_dist_s7.json
```

## 3. Goal 23 OOD gate
```
[ood] in-distribution hit=0.401  budget=relative drop <= 35%
axis                        hit    drop  verdict
omega_22                  0.323   19.3%  ok
far_8_12m                 0.326   18.6%  ok
omega_25                  0.373    7.0%  ok
omega_30                  0.378    5.8%  ok
near_0p8_1p2m             0.393    1.9%  ok
delay_90ms                0.421    0.0%  ok
delay_120ms               0.437    0.0%  ok
depth_error_10pct         0.415    0.0%  ok
depth_error_15pct         0.408    0.0%  ok
[ood] all axes within budget
```
