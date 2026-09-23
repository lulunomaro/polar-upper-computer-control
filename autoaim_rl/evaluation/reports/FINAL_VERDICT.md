# FINAL VERDICT -- best_actor_v46_warmfire_s7

checkpoint `checkpoints\best_actor_v46_warmfire_s7.pt`, onnx `exports\actor_v46_warmfire_s7.onnx`, base_lead `ring_track`, distance buckets 0.0/0.25.

## 1. Goal 19 / 22 comparison (3 eval seeds x 128 envs x 200 steps)
```
[eval] scored_with base_lead=ring_track dr_extra=False two_plate_frac=0 spin_accel_max=0 static_frac=0 target_motion=static near/far=0/0.25
scenario              A      B      Z      E  policy  pol_d0  hits/ep(RL) hits/ep(d0) hits/ep(E)
spin_0_rad_s      0.765  0.782  0.782  0.636   0.489   0.636         7.13        8.89       8.89
spin_5_rad_s      0.334  0.352  0.352  0.380   0.396   0.380         4.88        4.10       4.10
spin_10_rad_s     0.319  0.354  0.354  0.393   0.404   0.393         5.12        4.50       4.50
spin_15_rad_s     0.339  0.407  0.407  0.388   0.407   0.388         4.80        4.53       4.53
spin_20_rad_s     0.384  0.433  0.433  0.393   0.390   0.393         4.36        4.19       4.19
mujoco           learned  forced     d0
spin_0_rad_s       0.444   0.416  0.652
spin_10_rad_s      0.327   0.371  0.399
spin_20_rad_s      0.683   0.500  0.389
[eval] wrote evaluation\reports\eval_best_actor_v46_warmfire_s7.json
```

## 2. Privileged-aim ceiling (analysis only)
```
scenario           oracle oracle h/ep       B       E  policy
spin_0_rad_s        0.490        5.20   0.636   0.636   0.489
spin_5_rad_s        0.421        3.60   0.380   0.380   0.396
spin_10_rad_s       0.419        3.79   0.393   0.393   0.404
spin_15_rad_s       0.405        3.62   0.388   0.388   0.407
spin_20_rad_s       0.386        3.53   0.393   0.393   0.390
[oracle] wrote evaluation\reports\oracle_best_actor_v46_warmfire_s7.json
```

## 3. Goal 23 OOD gate
```
[ood] in-distribution hit=0.356  budget=relative drop <= 35%
axis                        hit    drop  verdict
far_8_12m                 0.267   24.9%  ok
omega_25                  0.336    5.4%  ok
delay_120ms               0.343    3.5%  ok
omega_22                  0.352    1.1%  ok
delay_90ms                0.362    0.0%  ok
omega_30                  0.362    0.0%  ok
depth_error_10pct         0.356    0.0%  ok
depth_error_15pct         0.356    0.0%  ok
near_0p8_1p2m             0.406    0.0%  ok
[ood] all axes within budget
```

## 4. Goal 22 twelve-row twin vs MuJoCo table
```
twin �� = 3 �������� x 128 ���� x 200 ����MuJoCo �� = 3 ������ x 6 s��ÿ�� ~30-50 ��������������Լ ��0.15����ȡ��ֵ����

| ���� | twin ������ | twin ����0 | twin ����/�غ� | MuJoCo ������ | MuJoCo ����0 | ����� |
|---|---|---|---|---|---|---|
| Static | 0.454 | 0.581 | 6.69 | 0.449 | 0.516 | +0.006 |
| Translation | 0.105 | 0.187 | 1.13 | 0.293 | 0.249 | -0.188 |
| 5 rad/s spin | 0.407 | 0.388 | 4.70 | 0.427 | 0.463 | -0.019 |
| 10 rad/s spin | 0.403 | 0.389 | 4.86 | 0.513 | 0.408 | -0.110 |
| 15 rad/s spin | 0.417 | 0.401 | 4.92 | 0.396 | 0.457 | +0.021 |
| 20 rad/s spin | 0.393 | 0.380 | 4.22 | 0.399 | 0.406 | -0.007 |
| Spin + move | 0.117 | 0.154 | 1.22 | 0.492 | 0.446 | -0.375 |
| Spin reversal | 0.411 | 0.384 | 4.66 | 0.416 | 0.378 | -0.005 |
| PnP dropout 10% | 0.401 | 0.384 | 4.21 | 0.365 | 0.494 | +0.037 |
| High latency 120 ms | 0.459 | 0.348 | 5.48 | 0.479 | 0.437 | -0.020 |
| Low bullet speed 18 m/s | 0.346 | 0.360 | 3.91 | 0.503 | 0.430 | -0.157 |
| High inertia (0.7-1.3x, twin only) | 0.371 | 0.366 | 4.46 | - | - | - |
[table] wrote evaluation\reports\sim2sim_acceptance_best_actor_v46_warmfire_s7.md and evaluation\reports\sim2sim_acceptance_best_actor_v46_warmfire_s7.json
```
