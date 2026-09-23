# Why the recurrent policy loses to the analytic baselines (goal 19) -- measured, 2026-09-23

Owner: this file is produced by scripts/diag_memory_eval.py.  Every number below is measured on the
identical environment (ChainVecEnv), 128 envs x 200 steps = a 2 s episode, deterministic actions,
evaluation seed 1, CPU.  Raw output: evaluation/reports/memory_eval_diag.json and
memory_eval_diag_spin0.json.

    python scripts/diag_memory_eval.py --checkpoints checkpoints/best_actor_v8_s7.pt \
        --spins 0 5 10 --force-fire

## 1. The comparison harness was scoring the GRU with no memory

final_comparison.py, compare_baselines.py and train_recurrent_ppo.scenario_sweep called
policy.act(obs, critic, deterministic=True) without a hidden argument.  act then falls back to
initial_hidden, so the GRU was zeroed at *every* step: a recurrent policy was scored as a
memoryless MLP while Baseline B kept its own estimator.  The PPO rollout, the curriculum gate
(deterministic_hit_rate) and the exported ONNX all carry the hidden state, so the published
RL-vs-baseline tables were not measuring the policy that ships.

Measured size of that defect (best_actor_v8_s7):

| spin | RL memoryless | RL with memory | delta |
|---|---|---|---|
| 0 rad/s | 0.377 | 0.364 | -0.013 |
| 5 rad/s | 0.371 | 0.414 | +0.043 |
| 10 rad/s | 0.301 | 0.361 | +0.060 |

So it is a real but *small* defect: it costs 0.04-0.06 where motion matters and nothing at all on a
stationary target.  It does not explain the gap.  (final_comparison.py now threads the hidden state
by default; compare_baselines.py and scenario_sweep still do not.)

## 2. The trigger is not the bottleneck

Pinning the fire request to 1.0 (the environment's own gate still decides what leaves the barrel)
moves the hit rate by at most 0.02 in either direction:

| spin | memoryless | memoryless + fire held | memory | memory + fire held |
|---|---|---|---|---|
| 0 rad/s | 0.377 | 0.352 | 0.364 | 0.361 |
| 5 rad/s | 0.371 | 0.376 | 0.414 | 0.408 |
| 10 rad/s | 0.301 | 0.335 | 0.361 | 0.346 |

## 3. The aim head is the bottleneck: it emits a large offset where none is needed

Control policy "zero": delta = 0, trigger held open.  With the absolute action space
(--absolute_action) the impact point is meas + delta, so delta = 0 means "aim exactly at the
measured plate" -- which is the correct answer for a stationary target.

| spin | A: constant velocity | B: ring model | zero correction | RL memoryless | RL memory |
|---|---|---|---|---|---|
| 0 rad/s | 0.822 | 0.772 | **0.835** | 0.377 | 0.364 |
| 5 rad/s | 0.382 | 0.395 | 0.398 | 0.371 | 0.414 |
| 10 rad/s | 0.306 | 0.423 | 0.418 | 0.301 | 0.361 |

On a stationary target, doing nothing to the aim point scores 0.835 -- the best number measured by
any policy in this table -- while the trained policy scores 0.377.  The head is not failing to
learn a correction; it has learned a large *constant* one.  Mean emitted delta at spin 0:

| checkpoint | protocol | mean delta (x, y, z) m |
|---|---|---|
| best_actor_v8_s7 | memoryless | (+0.333, +0.169, -0.014) |
| best_actor_v8_s7 | memory | (+0.523, +0.299, -0.010) |
| best_actor_v2 | memoryless | (+0.355, -0.112, +0.039) |
| best_actor_v2 | memory | (+0.471, -0.180, +0.021) |

That is a 0.33-0.52 m bias in x on a 0.32 m plate: the shots that miss are missing because of a
self-inflicted offset, and carrying memory makes it *worse*, which is why threading the hidden
state did not rescue the spin-0 number.

## 4. Why this happens: the v2 recipe was re-selected

Both checkpoints were trained with --absolute_action --random_init_aim.  networks.py documents the
opposite choice as the fix it was already given:

* zero_init_aim defaults to True "so a residual policy begins at the analytic baseline instead of at
  a random offset (measured: a random head scored 0.12 where the baseline it is supposed to improve
  on scored 0.37-0.87 in the same harness)";
* ChainVecCfg documents the absolute form as having "made the policy learn a near-constant 0.5 m
  offset -- the baselines beat it 0.87 to 0.31 on a static target".

Section 3 above re-measures that same failure from the other side: the offset is still there in
v8/v9.  v9's recipe (v2 + threshold-scaled curriculum) inherits it, and the curriculum's first
stage is spin 0, exactly where the offset costs the most.

## 5. What this implies for the next run

1. Retrain with the aim head zero-initialised (drop --random_init_aim) and keep the absolute or
   residual action.  The policy then *starts* at 0.835 on the stationary stage instead of at 0.38,
   and only has to learn the lead where a lead exists.
2. Do not spend more iterations on curriculum thresholds until that is fixed: the spin-0 stage is
   not gated by the curriculum, it is gated by a bias the curriculum cannot see.
3. When comparing against the baselines, use the memory-carrying protocol (or state the memoryless
   ablation explicitly), and say which one is meant in any published table.
