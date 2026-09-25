# FINAL VERDICT -- best_actor

checkpoint `checkpoints\best_actor.pt`, onnx `exports\actor.onnx`, base_lead `ring_track`, distance buckets 0.0/0.25.

## 1. Goal 19 / 22 comparison (3 eval seeds x 128 envs x 200 steps)
```
[eval] MuJoCo distances from the twin's bucket mix: [0.655, 1.755, 4.703, 9.612]
[task] this checkpoint records no task identity (pre-2026-09-25 file): the base you passed (ring_track) cannot be verified against training
[eval] scored_with base_lead=ring_track dr_extra=False two_plate_frac=0 spin_accel_max=0 static_frac=0 target_motion=static near/far=0/0.25
scenario              A      B      Z      E  policy  pol_d0  hits/ep(RL) hits/ep(d0) hits/ep(E)
spin_0_rad_s      0.826  0.847  0.847  0.826   0.709   0.826        10.96       12.91      12.91
spin_5_rad_s      0.352  0.396  0.396  0.392   0.371   0.392         3.91        3.75       3.75
spin_10_rad_s     0.329  0.395  0.395  0.399   0.377   0.399         4.22        3.94       3.94
spin_15_rad_s     0.380  0.451  0.451  0.453   0.454   0.453         4.76        4.36       4.36
spin_20_rad_s     0.411  0.481  0.481  0.463   0.449   0.463         4.09        4.10       4.10
mujoco           learned  forced     d0
spin_0_rad_s       0.729   0.729  0.790
spin_10_rad_s      0.365   0.365  0.346
spin_20_rad_s      0.435   0.435  0.421
[eval] wrote evaluation\reports\eval_best_actor.json
```

## 2. Privileged-aim ceiling (analysis only)
```
scenario           oracle oracle h/ep       B       E  policy
spin_0_rad_s        0.770       11.83   0.762   0.762   0.668
spin_5_rad_s        0.426        3.73   0.352   0.352   0.360
spin_10_rad_s       0.385        3.96   0.391   0.391   0.371
spin_15_rad_s       0.363        3.60   0.418   0.418   0.405
spin_20_rad_s       0.335        2.93   0.419   0.419   0.401
[oracle] wrote evaluation\reports\oracle_best_actor.json
```

## 3. Goal 23 OOD gate
```
[report] in_distribution        hit=0.374 shots=10.1
[report] delay_90ms             hit=0.398 shots=10.0
[report] delay_120ms            hit=0.388 shots=9.9
[report] omega_22               hit=0.379 shots=8.3
[report] omega_25               hit=0.359 shots=8.2
[report] omega_30               hit=0.414 shots=8.6
[report] depth_error_10pct      hit=0.370 shots=10.1
[report] depth_error_15pct      hit=0.367 shots=10.1
[report] near_0p8_1p2m          hit=0.383 shots=9.1
[report] far_8_12m              hit=0.284 shots=14.1
[ood] scored_with base_lead=ring_track near/far=0.0/0.25
[ood] in-distribution hit=0.374  budget=relative drop <= 35%
axis                        hit    drop  verdict
far_8_12m                 0.284   24.0%  ok
omega_25                  0.359    4.0%  ok
depth_error_15pct         0.367    2.0%  ok
depth_error_10pct         0.370    1.1%  ok
delay_120ms               0.388    0.0%  ok
delay_90ms                0.398    0.0%  ok
near_0p8_1p2m             0.383    0.0%  ok
omega_22                  0.379    0.0%  ok
omega_30                  0.414    0.0%  ok
[ood] all axes within budget
```

## 4. Goal 22 twelve-row twin vs MuJoCo table
```
[table] distance mix for near/far = 0/0.25: [0.655, 1.755, 4.703, 9.612]
[task] this checkpoint records no task identity (pre-2026-09-25 file): the base you passed (ring_track) cannot be verified against training
twin �ఴ�� MuJoCo ��**��ͬ�ľ�������**������֣���Ȩƽ������twin �� = 3 �������� x 128 ���� x 200 ����MuJoCo �� = 3 ������ x 6 s��ÿ�� ~30-50 ��������������Լ ��0.15����ȡ��ֵ����

| ���� | twin ������ | twin ����0 | twin ����/�غ� | MuJoCo ������ | MuJoCo ����0 | ����� |
|---|---|---|---|---|---|---|
| Static | 0.709 | 0.826 | 10.96 | 0.854 | 0.902 | -0.146 |
| Translation | 0.059 | 0.131 | 0.73 | 0.090 | 0.126 | -0.032 |
| 5 rad/s spin | 0.371 | 0.392 | 3.91 | 0.347 | 0.335 | +0.024 |
| 10 rad/s spin | 0.377 | 0.399 | 4.22 | 0.355 | 0.352 | +0.022 |
| 15 rad/s spin | 0.454 | 0.453 | 4.76 | 0.400 | 0.478 | +0.054 |
| 20 rad/s spin | 0.449 | 0.463 | 4.09 | 0.432 | 0.455 | +0.017 |
| Spin + move | 0.152 | 0.246 | 1.56 | 0.227 | 0.228 | -0.075 |
| Spin reversal | 0.393 | 0.407 | 4.09 | 0.351 | 0.493 | +0.042 |
| PnP dropout 10% | 0.387 | 0.397 | 3.80 | 0.362 | 0.364 | +0.025 |
| High latency 120 ms | 0.578 | 0.496 | 6.39 | 0.437 | 0.476 | +0.142 |
| Low bullet speed 18 m/s | 0.390 | 0.413 | 3.87 | 0.357 | 0.406 | +0.033 |
| High inertia (0.7-1.3x, twin only) | 0.363 | 0.368 | 3.97 | - | - | - |
[table] wrote sim2sim_acceptance_best_actor.md and sim2sim_acceptance_best_actor.json
```
