"""Section 1c's pre-registered rules, executable: pass / fail / the no-decision band.

The point of pre-registering is that nobody reinterprets the result afterwards, and that only holds if
the rules are a program rather than a paragraph.  These tests pin each branch with a synthetic arm, so a
future edit cannot quietly widen the pass condition.
"""

from __future__ import annotations

import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
for _p in (ROOT, ROOT / "scripts"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from judge_shape_arm import CLEAN_REGRESSION_BUDGET, ZETAS, judge, main, verdict   # noqa: E402

SPINS = ("spin_0_rad_s", "spin_5_rad_s", "spin_10_rad_s", "spin_15_rad_s", "spin_20_rad_s")


def _write_report(directory: Path, name: str, policy_total: float, reference_total: float) -> None:
    """A report with the two sums the judge reads, spread over the five spin rows."""

    def rows(total):
        each = total / len(SPINS)
        return {spin: {"hits_per_episode": each} for spin in SPINS}

    strict = {spin: {"policy": {"hits_per_episode": policy_total / len(SPINS)}} for spin in SPINS}
    zero = {spin: {"policy_zero_delta": {"hits_per_episode": reference_total / len(SPINS)}}
            for spin in SPINS}
    payload = {"strict": strict, "ablation_delta_zero": zero}
    (directory / name).write_text(json.dumps(payload), encoding="utf8")


def _write_sweep(directory: Path, prefix: str, totals: dict[str, float], reference: float = 26.0):
    for zeta, total in totals.items():
        _write_report(directory, f"{prefix}_{zeta}.json", total, reference)


BASELINE = {"1.0": 25.67, "0.8": 23.84, "0.6": 23.25, "0.5": 22.95, "0.4": 22.13}


def _judge(tmp_path: Path, arm: dict[str, float]):
    _write_sweep(tmp_path, "eval_damping", BASELINE)
    _write_sweep(tmp_path, "arm", arm)
    from judge_shape_arm import load_sweep

    return judge(load_sweep("eval_damping", tmp_path), load_sweep("arm", tmp_path))


def test_an_arm_that_halves_the_shape_loss_passes(tmp_path):
    # baseline loses 25.67 - 23.25 = 2.42 at zeta=0.6; this arm loses 1.21
    arm = {"1.0": 25.67, "0.8": 24.46, "0.6": 24.46, "0.5": 24.10, "0.4": 23.20}
    outcome, reasons = verdict(_judge(tmp_path, arm))
    assert outcome == "pass", reasons


def test_a_loss_inside_the_band_is_a_no_decision(tmp_path):
    arm = {"1.0": 25.67, "0.8": 24.60, "0.6": 23.80, "0.5": 23.40, "0.4": 22.90}
    outcome, reasons = verdict(_judge(tmp_path, arm))
    assert outcome == "no_decision", reasons
    assert "rerun with a second seed" in reasons[0]


def test_an_arm_worse_than_the_delivered_one_fails(tmp_path):
    arm = {"1.0": 25.67, "0.8": 24.00, "0.6": 22.90, "0.5": 22.50, "0.4": 21.90}
    outcome, reasons = verdict(_judge(tmp_path, arm))
    assert outcome == "fail", reasons


def test_a_non_monotone_curve_fails_even_if_the_zeta_06_number_looks_good(tmp_path):
    arm = {"1.0": 25.67, "0.8": 25.00, "0.6": 24.46, "0.5": 24.80, "0.4": 24.00}
    outcome, reasons = verdict(_judge(tmp_path, arm))
    assert outcome == "fail" and "monotone" in reasons[0], reasons


def test_a_clean_line_regression_fails_on_its_own(tmp_path):
    arm = {"1.0": 25.67 - CLEAN_REGRESSION_BUDGET - 0.01, "0.8": 24.0, "0.6": 23.8,
           "0.5": 23.5, "0.4": 23.0}
    outcome, reasons = verdict(_judge(tmp_path, arm))
    assert outcome == "fail" and "clean line" in reasons[0], reasons


def test_missing_evaluations_stop_the_judge_instead_of_guessing_a_baseline(tmp_path):
    assert main(["--arm-prefix", "nope", "--dir", str(tmp_path)]) == 3


def test_the_band_bounds_are_the_baseline_numbers(tmp_path):
    """The judge must read the delivered arm's own sweep, not a remembered constant."""

    result = _judge(tmp_path, {"1.0": 25.67, "0.8": 24.60, "0.6": 23.80, "0.5": 23.40, "0.4": 22.90})
    assert abs(result["baseline_clean"] - BASELINE["1.0"]) < 1e-9
    assert abs(result["baseline_loss_at_0.6"] - (BASELINE["1.0"] - BASELINE["0.6"])) < 1e-9
    assert result["half_of_baseline_loss"] == result["baseline_loss_at_0.6"] / 2
