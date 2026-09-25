# FINAL VERDICT -- best_actor

checkpoint `checkpoints\best_actor.pt`, onnx `exports\actor.onnx`, base_lead `ring_track`, distance buckets 0.0/0.25.

## 1. Goal 19 / 22 comparison (3 eval seeds x 128 envs x 200 steps)
```
[eval] MuJoCo distances from the twin's bucket mix: [0.655, 1.755, 4.703, 9.612]
[task] this checkpoint records no task identity (pre-2026-09-25 file): the base you passed (ring_track) cannot be verified against training
[eval] scored_with base_lead=ring_track dr_extra=False two_plate_frac=0 spin_accel_max=0 static_frac=0 target_motion=static near/far=0/0.25
scenario              A      B      Z      E  policy  pol_d0  hits/ep(RL) hits/ep(d0) hits/ep(E)
spin_0_rad_s      0.731  0.712  0.712  0.674   0.735   0.674        10.26        9.95       9.95
spin_5_rad_s      0.296  0.398  0.398  0.355   0.308   0.355         3.80        3.62       3.62
spin_10_rad_s     0.332  0.474  0.474  0.460   0.452   0.460         4.87        4.52       4.52
spin_15_rad_s     0.343  0.439  0.439  0.439   0.434   0.439         4.14        4.02       4.02
spin_20_rad_s     0.352  0.435  0.435  0.426   0.423   0.426         4.27        3.93       3.93
mujoco           learned  forced     d0
spin_0_rad_s       0.798   0.798  0.800
spin_10_rad_s      0.342   0.342  0.425
spin_20_rad_s      0.413   0.413  0.388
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
[report] deployment fidelity: {'static_gate_omega': 0.5, 'static_gate_dwell_s': 0.2, 'static_gate_estimator': 'id', 'command_period_s': (0.05, 0.05), 'cmd_latency_s': (0.02, 0.02), 'ballistic_envelope': True}
[report] in_distribution        hit=0.442 shots=11.2
[report] delay_90ms             hit=0.418 shots=11.1
[report] delay_120ms            hit=0.419 shots=11.2
[report] omega_22               hit=0.423 shots=10.5
[report] omega_25               hit=0.398 shots=10.3
[report] omega_30               hit=0.413 shots=10.9
[report] depth_error_10pct      hit=0.434 shots=11.1
[report] depth_error_15pct      hit=0.418 shots=11.1
[report] near_0p8_1p2m          hit=0.441 shots=9.3
[report] far_8_12m              hit=0.277 shots=14.1
[ood] scored_with base_lead=ring_track near/far=0.0/0.25
[ood] in-distribution hit=0.442  budget=relative drop <= 35%
axis                        hit    drop  verdict
far_8_12m                 0.277   37.3%  OUT OF BUDGET
omega_25                  0.398    9.8%  ok
omega_30                  0.413    6.6%  ok
delay_90ms                0.418    5.5%  ok
depth_error_15pct         0.418    5.5%  ok
delay_120ms               0.419    5.2%  ok
omega_22                  0.423    4.3%  ok
depth_error_10pct         0.434    1.8%  ok
near_0p8_1p2m             0.441    0.1%  ok
[ood] 1 axis(es) outside budget: far_8_12m (37%)

[stderr]
```

## 4. Goal 22 twelve-row twin vs MuJoCo table
```
[table] distance mix for near/far = 0/0.25: [0.655, 1.755, 4.703, 9.612]
[task] this checkpoint records no task identity (pre-2026-09-25 file): the base you passed (ring_track) cannot be verified against training

[stderr]
Traceback (most recent call last):
  File "D:\claude2\fangzhen\refs\polar-upper-computer-control\autoaim_rl\scripts\sim2sim_acceptance_table.py", line 396, in <module>
    raise SystemExit(main())
                     ^^^^^^
  File "D:\claude2\fangzhen\refs\polar-upper-computer-control\autoaim_rl\scripts\sim2sim_acceptance_table.py", line 390, in main
    print("\n".join(markdown.splitlines()[4:]))
UnicodeEncodeError: 'gbk' codec can't encode character '\u0302' in position 17: illegal multibyte sequence
```
