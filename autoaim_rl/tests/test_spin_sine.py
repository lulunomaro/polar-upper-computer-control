"""Sinusoidal spin (goal §9 "variable spin"): the ring's rate follows base + amp*sin(2*pi*f*t)."""

from __future__ import annotations

from pathlib import Path
import sys
import unittest

import torch

ROOT = Path(__file__).resolve().parents[1]
for path in (ROOT, ROOT / "scripts"):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from gimbal_lab.envs.chain_vec_env import ChainVecCfg, ChainVecEnv  # noqa: E402


def _roll(cfg: ChainVecCfg, steps: int = 100) -> torch.Tensor:
    env = ChainVecEnv(num_envs=32, cfg=cfg, seed=3, device="cpu")
    env.reset()
    action = torch.zeros(env.num_envs, 4)
    action[:, 3] = -1.0
    spins = []
    for _ in range(steps):
        env.step(action.numpy())
        spins.append(env.spin.clone())
    return torch.stack(spins)


class SpinSineTest(unittest.TestCase):
    def test_default_is_unchanged(self):
        spins = _roll(ChainVecCfg(spin_rad_s=(7.0, 7.0), episode_seconds=2.0))
        self.assertTrue(torch.allclose(spins, torch.full_like(spins, 7.0)))

    def test_rate_follows_the_sine_and_stays_inside_the_envelope(self):
        spins = _roll(ChainVecCfg(spin_rad_s=(8.0, 8.0), spin_sine_amp_rad_s=12.0,
                                  spin_sine_hz=1.0, episode_seconds=2.0))
        self.assertGreaterEqual(float(spins.min()), -4.0 - 1e-3)
        self.assertLessEqual(float(spins.max()), 20.0 + 1e-3)
        # a full period at 1 Hz within the 1 s window: the rate must both rise well above and dip below
        # the nominal 8 rad/s
        self.assertGreater(float(spins.max()), 15.0)
        self.assertLess(float(spins.min()), 0.0)

    def test_net_phase_advance_over_a_period_is_the_nominal_rate(self):
        """sin integrates to zero, so one full period advances the phase by base * T."""

        cfg = ChainVecCfg(spin_rad_s=(10.0, 10.0), spin_sine_amp_rad_s=10.0, spin_sine_hz=1.0,
                          episode_seconds=2.0)
        env = ChainVecEnv(num_envs=8, cfg=cfg, seed=5, device="cpu")
        env.reset()
        action = torch.zeros(env.num_envs, 4)
        action[:, 3] = -1.0
        start = env.phase.clone()
        for _ in range(100):                       # 1 s at 100 Hz
            env.step(action.numpy())
        advance = (env.phase - start) * env.spin_dir
        self.assertTrue(torch.allclose(advance, torch.full_like(advance, 10.0), atol=0.15))


def _sine_signature(text: str) -> tuple:
    """The three numbers that identify a scenario, with the amplitude sign normalised away.

    The report writes ``0 ±5 rad/s, 1 Hz`` and the JSON keys it ``sine 0 +-5 rad/s, 1 Hz``; both reduce
    to (base, amplitude, frequency), so matching on the signature survives the two spellings.
    """

    import re

    return tuple(abs(float(number)) for number in re.findall(r"\d+(?:\.\d+)?", text))


def test_the_report_table_quotes_the_artefact_it_was_measured_with():
    """The sinusoidal table is read off as evidence, so it must be derived from the JSON, not copied.

    The same failure hit the B1 report: 2a3d5aa changed the twin's tracker bootstrap, the probe moved, and
    the prose kept quoting the old task for hours because nothing compared the two.  Every cell of the
    table is checked here against ``spin_sine_delivered.json``.
    """

    import json

    reports = ROOT / "evaluation" / "reports"
    data = json.loads((reports / "spin_sine_delivered.json").read_text(encoding="utf8"))
    assert data["base_lead"] == "ring_track"
    assert Path(data["checkpoint"]).name == "best_actor.pt"
    rows = {_sine_signature(key): row for key, row in data["rows"].items()}
    assert len(rows) == len(data["rows"]) == 7

    text = (reports / "SPIN_SINE_20260924.md").read_text(encoding="utf8")
    seen = 0
    for line in text.splitlines():
        if not line.startswith("| 正弦"):
            continue
        cells = [cell.strip().strip("*").strip() for cell in line.split("|")[1:-1]]
        assert len(cells) == 6, cells
        label, numbers = cells[0], cells[1:]
        # the report sets negatives with U+2212 (typographic minus); the JSON formats with ASCII "-",
        # so normalise before comparing -- the B1 guard does the same
        numbers = [value.replace("\u2212", "-") for value in numbers]
        row = rows.get(_sine_signature(label))
        assert row is not None, (label, sorted(rows))
        seen += 1
        assert numbers[0] == f"{row['policy_hit_rate']:.3f}", (label, numbers[0])
        assert numbers[1] == f"{row['policy_hits']:.2f}", (label, numbers[1])
        assert numbers[2] == f"{row['env_hits']:.2f}", (label, numbers[2])
        assert numbers[3] == f"{row['baseline_b_hits']:.2f}", (label, numbers[3])
        assert numbers[4] == f"{row['head']:+.2f}", (label, numbers[4])
    assert seen == 7


def test_the_two_recorded_sinusoidal_runs_are_identical():
    """Bit-reproducible, so a shifted number means the task moved rather than the seed."""

    reports = ROOT / "evaluation" / "reports"
    assert (reports / "spin_sine_delivered.json").read_bytes() == \
        (reports / "spin_sine_delivered_rerun.json").read_bytes()


if __name__ == "__main__":
    unittest.main()
