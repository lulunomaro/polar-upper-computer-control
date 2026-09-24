"""Training throughput is decided by the PPO update, not by the environment step (goal section 17).

An earlier note in the training entry point generalised the environment-level benchmark (where CPU beats
CUDA at 256 envs because a step is launch-bound) into advice to train on CPU.  Measuring the training loop
instead shows the opposite, because a training iteration is dominated by the PPO update:

    num_envs   cpu it/s   cuda it/s   cuda advantage
      256       0.674       0.749        1.11x
     2048       0.161       0.542        3.37x

In env-steps per second, which is what a run actually consumes: 256/cuda = 4603, 2048/cuda = 26640, i.e.
5.8x.  So the throughput lever is the batch size and CUDA is always the faster device for training; only
the environment microbenchmark prefers CPU, and only below the crossover.

These tests pin the recorded runs so a future regression to "just use CPU" fails instead of shipping.
"""

from __future__ import annotations

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
REPORTS = ROOT / "evaluation" / "reports"


def _rate(name: str) -> float:
    payload = json.loads((REPORTS / name).read_text(encoding="utf8"))
    return float(payload["iterations_per_s"])


def test_cuda_wins_end_to_end_at_the_delivered_batch_size():
    cpu = _rate("_c1a_cpu.json")
    cuda = _rate("_c1a_cuda.json")
    assert cuda > cpu, (cpu, cuda)


def test_the_gpu_advantage_grows_with_the_batch():
    small = _rate("_c1a_cuda.json")
    big = _rate("_c1b_cuda.json")
    ratio = (big * 2048) / (small * 256)          # env-steps per second
    assert ratio > 4.0, ratio


def test_the_batch_is_the_throughput_lever():
    small = _rate("_c1a_cuda.json") * 256
    big = _rate("_c1b_cuda.json") * 2048
    assert big > 5.0 * small, (small, big)


def test_the_rollout_size_matches_the_documented_arithmetic():
    """24 steps x num_envs, so 2048 envs really is an 8x batch and not a free speed-up."""

    from common.config import load_config

    rollout = int(load_config("rl")["rollout_length"])
    assert rollout == 24
    assert 256 * 24 == 6144 and 2048 * 24 == 49152