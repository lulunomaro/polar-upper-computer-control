# FINAL VERDICT -- best_actor_v47_warmfire_s5

checkpoint `checkpoints\best_actor_v47_warmfire_s5.pt`, onnx `exports\actor_v47_warmfire_s5.onnx`, base_lead `ring_track`, distance buckets 0.0/0.25.

## 1. Goal 19 / 22 comparison (3 eval seeds x 128 envs x 200 steps)
```
[eval] scored_with base_lead=ring_track dr_extra=False two_plate_frac=0 spin_accel_max=0 static_frac=0 target_motion=static near/far=0/0.25
scenario              A      B      Z      E  policy  pol_d0  hits/ep(RL) hits/ep(d0) hits/ep(E)
spin_0_rad_s      0.765  0.782  0.782  0.636   0.539   0.636         7.75        8.89       8.89
spin_5_rad_s      0.334  0.352  0.352  0.380   0.365   0.380         4.41        4.10       4.10
spin_10_rad_s     0.319  0.354  0.354  0.393   0.403   0.393         4.88        4.50       4.50
spin_15_rad_s     0.339  0.407  0.407  0.388   0.388   0.388         4.49        4.53       4.53
spin_20_rad_s     0.384  0.433  0.433  0.393   0.397   0.393         4.09        4.19       4.19
mujoco           learned  forced     d0
spin_0_rad_s       0.625   0.625  0.652
spin_10_rad_s      0.520   0.520  0.399
spin_20_rad_s      0.400   0.400  0.389
[eval] wrote evaluation\reports\eval_best_actor_v47_warmfire_s5.json
```

## 2. Privileged-aim ceiling (analysis only)
```
scenario           oracle oracle h/ep       B       E  policy
spin_0_rad_s        0.490        5.20   0.636   0.636   0.539
spin_5_rad_s        0.421        3.60   0.380   0.380   0.365
spin_10_rad_s       0.419        3.79   0.393   0.393   0.403
spin_15_rad_s       0.405        3.62   0.388   0.388   0.388
spin_20_rad_s       0.386        3.53   0.393   0.393   0.397
[oracle] wrote evaluation\reports\oracle_best_actor_v47_warmfire_s5.json
```

## 3. Goal 23 OOD gate
```
[report] in_distribution        hit=0.385 shots=11.2
[report] delay_90ms             hit=0.416 shots=11.2
[report] delay_120ms            hit=0.405 shots=11.2
[report] omega_22               hit=0.369 shots=9.5
[report] omega_25               hit=0.357 shots=9.8
[report] omega_30               hit=0.380 shots=9.7
[report] depth_error_10pct      hit=0.389 shots=11.2
[report] depth_error_15pct      hit=0.381 shots=11.2
[report] near_0p8_1p2m          hit=0.410 shots=9.3
[report] far_8_12m              hit=0.309 shots=14.2
[ood] in-distribution hit=0.385  budget=relative drop <= 35%
axis                        hit    drop  verdict
far_8_12m                 0.309   19.9%  ok
omega_25                  0.357    7.3%  ok
omega_22                  0.369    4.3%  ok
omega_30                  0.380    1.4%  ok
depth_error_15pct         0.381    1.1%  ok
delay_90ms                0.416    0.0%  ok
delay_120ms               0.405    0.0%  ok
depth_error_10pct         0.389    0.0%  ok
near_0p8_1p2m             0.410    0.0%  ok
[ood] all axes within budget
```

## 4. Goal 22 twelve-row twin vs MuJoCo table
```
twin �� = 3 �������� x 128 ���� x 200 ����MuJoCo �� = 3 ������ x 6 s��ÿ�� ~30-50 ��������������Լ ��0.15����ȡ��ֵ����

| ���� | twin ������ | twin ����0 | twin ����/�غ� | MuJoCo ������ | MuJoCo ����0 | ����� |
|---|---|---|---|---|---|---|
| Static | 0.480 | 0.581 | 6.95 | 0.554 | 0.516 | -0.074 |
| Translation | 0.109 | 0.187 | 1.18 | 0.223 | 0.249 | -0.114 |
| 5 rad/s spin | 0.378 | 0.388 | 4.29 | 0.450 | 0.463 | -0.072 |
| 10 rad/s spin | 0.382 | 0.389 | 4.48 | 0.486 | 0.408 | -0.105 |
| 15 rad/s spin | 0.389 | 0.401 | 4.47 | 0.427 | 0.457 | -0.038 |
| 20 rad/s spin | 0.390 | 0.380 | 3.99 | 0.453 | 0.406 | -0.064 |
| Spin + move | 0.112 | 0.154 | 1.18 | 0.469 | 0.446 | -0.357 |
| Spin reversal | 0.377 | 0.384 | 4.25 | 0.394 | 0.378 | -0.017 |
| PnP dropout 10% | 0.387 | 0.384 | 4.04 | 0.420 | 0.494 | -0.033 |
| High latency 120 ms | 0.439 | 0.348 | 4.96 | 0.441 | 0.437 | -0.001 |
| Low bullet speed 18 m/s | 0.333 | 0.360 | 3.56 | 0.343 | 0.430 | -0.010 |
| High inertia (0.7-1.3x, twin only) | 0.379 | 0.366 | 4.38 | - | - | - |
[table] wrote evaluation\reports\sim2sim_acceptance_best_actor_v47_warmfire_s5.md and evaluation\reports\sim2sim_acceptance_best_actor_v47_warmfire_s5.json
```
