# FINAL VERDICT -- best_actor

checkpoint `checkpoints\best_actor.pt`, onnx `exports\actor.onnx`, base_lead `ring_track`, distance buckets 0.0/0.0.

## 1. Goal 19 / 22 comparison (3 eval seeds x 128 envs x 200 steps)
```
[eval] scored_with base_lead=ring_track dr_extra=False two_plate_frac=0 spin_accel_max=0 static_frac=0 target_motion=static near/far=0/0
scenario              A      B      Z      E  policy  pol_d0  hits/ep(RL) hits/ep(d0) hits/ep(E)
spin_0_rad_s      0.850  0.853  0.853  0.762   0.591   0.762         8.33       10.44      10.45
spin_5_rad_s      0.326  0.364  0.364  0.387   0.407   0.385         4.74        3.94       3.96
spin_10_rad_s     0.356  0.377  0.377  0.423   0.451   0.424         5.18        4.53       4.52
spin_15_rad_s     0.391  0.447  0.447  0.408   0.409   0.407         4.40        4.36       4.36
spin_20_rad_s     0.389  0.465  0.465  0.406   0.411   0.406         4.02        3.93       3.94
mujoco           learned  forced     d0
spin_0_rad_s       0.593   0.477  0.652
spin_10_rad_s      0.424   0.457  0.399
spin_20_rad_s      0.513   0.425  0.389
[eval] wrote evaluation\reports\eval_best_actor.json
```

## 2. Privileged-aim ceiling (analysis only)
```
scenario           oracle oracle h/ep       B       E  policy
spin_0_rad_s        0.551        5.40   0.762   0.762   0.591
spin_5_rad_s        0.442        3.33   0.387   0.387   0.407
spin_10_rad_s       0.437        3.34   0.423   0.423   0.451
spin_15_rad_s       0.399        3.22   0.408   0.408   0.409
spin_20_rad_s       0.440        3.34   0.406   0.406   0.411
[oracle] wrote evaluation\reports\oracle_best_actor.json
```

## 3. Goal 23 OOD gate
```
[ood] in-distribution hit=0.427  budget=relative drop <= 35%
axis                        hit    drop  verdict
far_8_12m                 0.262   38.7%  OUT OF BUDGET
omega_25                  0.388    9.3%  ok
delay_120ms               0.426    0.3%  ok
delay_90ms                0.441    0.0%  ok
omega_22                  0.431    0.0%  ok
omega_30                  0.440    0.0%  ok
depth_error_10pct         0.437    0.0%  ok
depth_error_15pct         0.432    0.0%  ok
near_0p8_1p2m             0.486    0.0%  ok
[ood] 1 axis(es) outside budget: far_8_12m (39%)

[stderr]
```

## 4. Goal 22 twelve-row twin vs MuJoCo table
```
twin �� = 3 �������� x 128 ���� x 200 ����MuJoCo �� = 3 ������ x 6 s��ÿ�� ~30-50 ��������������Լ ��0.15����ȡ��ֵ����

| ���� | twin ������ | twin ����0 | twin ����/�غ� | MuJoCo ������ | MuJoCo ����0 | ����� |
|---|---|---|---|---|---|---|
| Static | 0.547 | 0.699 | 7.80 | 0.510 | 0.516 | +0.037 |
| Translation | 0.142 | 0.264 | 1.53 | 0.316 | 0.249 | -0.174 |
| 5 rad/s spin | 0.418 | 0.371 | 4.59 | 0.450 | 0.463 | -0.032 |
| 10 rad/s spin | 0.442 | 0.409 | 5.18 | 0.478 | 0.408 | -0.036 |
| 15 rad/s spin | 0.429 | 0.422 | 4.47 | 0.390 | 0.457 | +0.039 |
| 20 rad/s spin | 0.419 | 0.396 | 3.93 | 0.393 | 0.406 | +0.025 |
| Spin + move | 0.152 | 0.207 | 1.53 | 0.340 | 0.446 | -0.188 |
| Spin reversal | 0.426 | 0.396 | 4.62 | 0.437 | 0.378 | -0.012 |
| PnP dropout 10% | 0.445 | 0.409 | 4.34 | 0.380 | 0.494 | +0.065 |
| High latency 120 ms | 0.452 | 0.344 | 5.17 | 0.500 | 0.437 | -0.047 |
| Low bullet speed 18 m/s | 0.404 | 0.407 | 4.59 | 0.361 | 0.430 | +0.043 |
| High inertia (0.7-1.3x, twin only) | 0.414 | 0.384 | 4.49 | - | - | - |
[table] wrote evaluation\reports\sim2sim_acceptance_best_actor.md and evaluation\reports\sim2sim_acceptance_best_actor.json
```
