# FINAL VERDICT -- best_actor

checkpoint `checkpoints\best_actor.pt`, onnx `exports\actor.onnx`, base_lead `ring_track`, distance buckets 0.0/0.25.

## 1. Goal 19 / 22 comparison (3 eval seeds x 128 envs x 200 steps)
```
[eval] MuJoCo distances from the twin's bucket mix: [0.655, 1.755, 4.703, 9.612]
[eval] scored_with base_lead=ring_track dr_extra=False two_plate_frac=0 spin_accel_max=0 static_frac=0 target_motion=static near/far=0/0.25
scenario              A      B      Z      E  policy  pol_d0  hits/ep(RL) hits/ep(d0) hits/ep(E)
spin_0_rad_s      0.765  0.782  0.782  0.643   0.543   0.643         7.88        9.07       9.07
spin_5_rad_s      0.334  0.352  0.352  0.386   0.372   0.386         4.43        4.14       4.14
spin_10_rad_s     0.319  0.354  0.354  0.398   0.398   0.398         4.77        4.50       4.50
spin_15_rad_s     0.339  0.407  0.407  0.386   0.395   0.386         4.55        4.52       4.52
spin_20_rad_s     0.384  0.433  0.433  0.384   0.375   0.384         4.04        4.13       4.13
mujoco           learned  forced     d0
spin_0_rad_s       0.729   0.729  0.790
spin_10_rad_s      0.365   0.365  0.346
spin_20_rad_s      0.435   0.435  0.421
[eval] wrote evaluation\reports\eval_best_actor.json
```

## 2. Privileged-aim ceiling (analysis only)
```
scenario           oracle oracle h/ep       B       E  policy
spin_0_rad_s        0.543        6.03   0.643   0.643   0.543
spin_5_rad_s        0.428        3.65   0.386   0.386   0.372
spin_10_rad_s       0.398        3.70   0.398   0.398   0.398
spin_15_rad_s       0.401        3.59   0.386   0.386   0.395
spin_20_rad_s       0.378        3.54   0.384   0.384   0.375
[oracle] wrote evaluation\reports\oracle_best_actor.json
```

## 3. Goal 23 OOD gate
```
[report] in_distribution        hit=0.372 shots=11.2
[report] delay_90ms             hit=0.407 shots=11.2
[report] delay_120ms            hit=0.395 shots=11.1
[report] omega_22               hit=0.384 shots=9.5
[report] omega_25               hit=0.373 shots=9.8
[report] omega_30               hit=0.407 shots=9.7
[report] depth_error_10pct      hit=0.383 shots=11.2
[report] depth_error_15pct      hit=0.374 shots=11.2
[report] near_0p8_1p2m          hit=0.397 shots=9.3
[report] far_8_12m              hit=0.295 shots=14.2
[ood] scored_with base_lead=ring_track near/far=0.0/0.25
[ood] in-distribution hit=0.372  budget=relative drop <= 35%
axis                        hit    drop  verdict
far_8_12m                 0.295   20.6%  ok
delay_120ms               0.395    0.0%  ok
delay_90ms                0.407    0.0%  ok
depth_error_10pct         0.383    0.0%  ok
depth_error_15pct         0.374    0.0%  ok
near_0p8_1p2m             0.397    0.0%  ok
omega_22                  0.384    0.0%  ok
omega_25                  0.373    0.0%  ok
omega_30                  0.407    0.0%  ok
[ood] all axes within budget
```

## 4. Goal 22 twelve-row twin vs MuJoCo table
```
[table] distance mix for near/far = 0/0.25: [0.655, 1.755, 4.703, 9.612]
twin �� = 3 �������� x 128 ���� x 200 ����MuJoCo �� = 3 ������ x 6 s��ÿ�� ~30-50 ��������������Լ ��0.15����ȡ��ֵ����

| ���� | twin ������ | twin ����0 | twin ����/�غ� | MuJoCo ������ | MuJoCo ����0 | ����� |
|---|---|---|---|---|---|---|
| Static | 0.543 | 0.643 | 7.88 | 0.854 | 0.902 | -0.311 |
| Translation | 0.060 | 0.134 | 0.72 | 0.090 | 0.126 | -0.031 |
| 5 rad/s spin | 0.372 | 0.386 | 4.43 | 0.347 | 0.335 | +0.026 |
| 10 rad/s spin | 0.398 | 0.398 | 4.77 | 0.355 | 0.352 | +0.042 |
| 15 rad/s spin | 0.395 | 0.386 | 4.55 | 0.400 | 0.478 | -0.005 |
| 20 rad/s spin | 0.375 | 0.384 | 4.04 | 0.432 | 0.455 | -0.057 |
| Spin + move | 0.150 | 0.219 | 1.74 | 0.227 | 0.228 | -0.077 |
| Spin reversal | 0.389 | 0.387 | 4.47 | 0.351 | 0.493 | +0.038 |
| PnP dropout 10% | 0.403 | 0.391 | 4.27 | 0.362 | 0.364 | +0.041 |
| High latency 120 ms | 0.436 | 0.352 | 5.07 | 0.437 | 0.476 | -0.001 |
| Low bullet speed 18 m/s | 0.345 | 0.357 | 3.74 | 0.357 | 0.406 | -0.012 |
| High inertia (0.7-1.3x, twin only) | 0.390 | 0.365 | 4.71 | - | - | - |
[table] wrote sim2sim_acceptance_best_actor.md and sim2sim_acceptance_best_actor.json
```
