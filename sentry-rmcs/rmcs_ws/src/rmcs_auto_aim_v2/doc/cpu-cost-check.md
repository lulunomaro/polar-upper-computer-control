# Historical pre-07 measured-ray candidate: isolated CPU-cost check

**Historical baseline only:** “final candidate” in the retained tables means the accepted 04 measured-ray candidate before 07. These distributions are not timings of the new fixed-yaw pitch candidate. The separate 07 paired costs and unchanged hardware/1 kHz limitations are in [center-waiting-pitch-delivery.md](center-waiting-pitch-delivery.md). No CPU benchmark has been run by this package preparation.

## Conclusion

**A 1 kHz production budget is not validated.** The package default executor rate is 1000 Hz, leaving 1 ms for the entire update, not just `FireController::aim`. On this shared cloud CPU, the final 0.38 m candidate exceeded 1 ms in 26 of 10240 wall-time samples and 9 thread-CPU samples. Its maximum thread CPU sample was **4.320 ms**, so the observed tails cannot all be dismissed as preemption. A separate earlier final-code run recorded 28.466 ms wall time. No measured-ray gate, finite-value protection, convergence bound, or production model parameter was removed to improve timing.

The separate captured user configuration and simulation use 100 Hz in relevant contexts. They do not establish that the package's 1000 Hz default is feasible. These are single-thread isolated function measurements, not hardware throughput, end-to-end ROS timing, hard-real-time bounds, or hit-rate results.

## Final paired run: identical targets and measured poses

All three executables consume the exact same target sequence and `common_measured_poses.csv`. That table was generated outside timing from the final 0.38 m candidate's settled commands. The original center algorithm and zero-offset candidate do not receive poses recomputed for their own commands. This makes the comparison genuinely same-target/same-measured-state, while exercising firing-eligible paths.

Wall time in microseconds per complete `FireController::aim` call:

| Algorithm | Mean | p50 | p95 | p99 | Maximum | Samples > 1 ms |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Existing center algorithm | 3.817 | 4.647 | 7.672 | 8.032 | 73.340 | 0 |
| Final candidate, zero muzzle | 45.547 | 32.519 | 120.651 | 161.893 | 879.261 | 0 |
| Final candidate, 0.38 m muzzle | 220.166 | 169.785 | 518.580 | 737.089 | 6107.065 | 26 |

Thread CPU time, in microseconds:

| Algorithm | Mean | p50 | p95 | p99 | Maximum | Samples > 1 ms |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Existing center algorithm | 4.004 | 4.787 | 7.902 | 8.253 | 73.589 | 0 |
| Final candidate, zero muzzle | 45.641 | 32.728 | 120.829 | 161.970 | 428.245 | 0 |
| Final candidate, 0.38 m muzzle | 215.188 | 169.932 | 517.016 | 698.245 | 4319.823 | 9 |

Each variant has 10240 timed calls after 2560 warmup calls. Percentiles use the nearest-rank order statistic. None of these paired-run wall samples exceeded 10 ms; that observation does not erase the earlier final-code run's longer tails.

Measured-ray branch coverage, counted only after warmup:

| Algorithm | Branch calls / timed calls | Call fraction | Gate passes / branch calls |
| --- | ---: | ---: | ---: |
| Existing center algorithm | 0 / 10240 | 0% | Not applicable |
| Final candidate, zero muzzle | 1600 / 10240 | 15.625% | 1600 / 1600 |
| Final candidate, 0.38 m muzzle | 2464 / 10240 | 24.0625% | 2464 / 2464 |

The 100% conditional gate-pass fractions apply only to these selected settled-pose benchmark inputs. They are not accuracy or hit rates, and this timing set does not separately characterize measured-ray rejection latency. The independent 31104-case correctness matrix supplies positive/negative yaw/pitch and calibration-offset rejection coverage, not deployment timing.

## Tails and CPU versus wall interpretation

The 0.38 m maximum wall sample is case 574: distance 2.5 m, omega +35 rad/s, phase 5.8904862255 rad; wall 6107.065 µs, thread CPU 210.373 µs. That particular excess is predominantly elapsed time outside this thread's CPU execution.

The maximum thread CPU sample is a different case, 587: distance 2.5 m, omega +150 rad/s, phase 2.1598449493 rad; wall 4319.176 µs, thread CPU 4319.823 µs. The same input's other CPU repetitions are approximately 152–207 µs, but the measured 4.320 ms CPU sample remains part of the result. Thread-clock resolution, CPU frequency, cache effects, virtualization and measurement overhead were not isolated. We neither attribute all tails to scheduling nor claim a deterministic algorithmic worst-case bound.

Thread timing uses `CLOCK_THREAD_CPUTIME_ID` around the wall measurement; it includes both steady-clock reads and timer-call overhead at its boundaries. Wall timing uses `std::chrono::steady_clock` immediately around `aim`. Therefore the two intervals are not strictly identical, particularly at the baseline's few-microsecond scale.

## Prior final-code run retained

Before the common-pose paired rerun, the same frozen final production code was timed with each algorithm's own settled-aligned measured pose, without benchmark branch counters. This run is not a same-measured-state comparison, but its observed long tails remain relevant and are not replaced by the faster paired run.

| Algorithm | Mean wall µs | p50 | p95 | p99 | Maximum | > 1 ms | > 10 ms |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Existing center algorithm | 4.073 | 4.667 | 7.671 | 8.132 | 440.293 | 0 | 0 |
| Final candidate, zero muzzle | 81.584 | 33.570 | 129.184 | 208.484 | 15878.584 | 62 | 6 |
| Final candidate, 0.38 m muzzle | 361.659 | 170.056 | 581.255 | 5427.113 | 28465.802 | 248 | 35 |

Raw evidence for this historical run remains in the original investigation archive; it is not included in the source-only delivery. No thread CPU clock was recorded there, so its wall tails cannot be decomposed retrospectively.

A still earlier historical run used rejected candidate b950cbbe, a fixed yaw=pitch=0 and zero shots. It did not exercise the new measured-ray branch. Its old 100 Hz function-budget observation is not final-candidate evidence.

## Environment and sampling

- CPU: AMD EPYC 9V74 80-Core Processor exposed by `/proc/cpuinfo`; allowed logical CPUs 0–8. One process thread, unpinned on shared cloud resources. No exclusive core or clock-frequency guarantee.
- Compiler: g++-14, Debian 14.2.0-19.
- Flags: `-std=c++23 -O2 -DNDEBUG -Wall -Wextra -Wpedantic -Werror`. No sanitizer, `-ffast-math`, or `-march=native`. Syntax checks precede compilation.
- The baseline was the existing center-time algorithm with its already-added actual-alignment gate. The historical five-production-file experimental patch SHA256 was `f278e170cff4927bc64fc2cf3d4612afee66b2097bedaa926197966f286f91ae`.
- The benchmark creates a separate `counted_fire_control.cpp` copy with only two counter increments at the measured gate. Production files remain unchanged and their SHA256 values are recorded. Candidate wall times include this small instrumentation; baseline has no measured branch to count.
- 1280 predefined cases: distances 1.2/2.5/5/8 m; target center Y=0.15 m; radius 0.31 m; four radial vertical plates; 32 equally spaced phases; omega ±13/20/35/150/500 rad/s. The 150/500 values are numerical stress tests, not a claim of physical realism.
- Projectile speed 18 m/s; observation age 25 ms; configured shoot delay 40 ms, identical across variants.
- Deterministic shuffle seed 20261011, two warmup and eight timed repetitions of each case. Constructors, state update, input generation, pose-table generation/loading, shuffle, and result-buffer allocation are outside timing. Aim-internal allocation, clone, prediction, ballistic solves and firing gates are included.
- A static assertion verifies the selected production `Clock` equals `std::chrono::steady_clock`; no simulator clock shim is used for timing.

## Nonconvergence coverage

Untimed diagnostics independently re-evaluate the last front-plane contact of each exhausted 16-step solve. Counted cases require no overall contact and a finite final time residual above the 1 µs convergence epsilon. They belong to the same input domain that was timed.

- Zero muzzle: 460 no-contact cases, including 220 verified iteration-cap nonconvergence cases. Example distance 1.2 m, omega -500 rad/s, phase π/4, residual 514.036 µs after 16 steps.
- 0.38 m muzzle: 452 no-contact cases, including 220 verified cap cases. Example distance 1.2 m, omega -500 rad/s, phase 0, residual 2.820 µs after 16 steps.

All failures remain fail-closed. Faster stress-case averages can result from early rejection and do not establish good worst-case behavior.

## Reproduction scope

This document preserves previously measured results and limitations. The local CPU experiment driver, its old comparison source, instrumented copies, common-pose CSV and raw sample CSVs are not included in this source-only delivery. Therefore the investigation's shell command is intentionally not presented as a runnable package command, and these numbers are not claimed reproducible from the patch bundle alone.

For the delivered production correctness tests use `test/standalone_contracts/README.md`. That target is not a CPU timing benchmark. A new CPU experiment must record its compiler, inputs, instrumentation, machine load, wall/thread clocks and complete source hashes; it cannot silently inherit these historical measurements.

The production model remains drag coefficient 0.003 with 5 ms integration. The separate frozen v3 no-air-drag, 0.5 ms physics differs; no fixture-specific model adjustment was made.
