"""Apply RETRAIN_PLAN section 1c's pre-registered rules to a shape-axis arm, mechanically.

    python scripts/judge_shape_arm.py --arm-prefix eval_damping_v55 --out evaluation/reports/shape_verdict.json

The pre-registration exists so the verdict is not a judgement call after the fact; this is the rest of
that sentence.  It reads five ``<prefix>_{1.0,0.8,0.6,0.5,0.4}.json`` evaluations of the arm plus the
delivered arm's own sweep (the baseline, ``eval_damping_*``), and decides:

* **clean line**: the arm's zeta=1.0 total must be within 0.5 hits/episode of the baseline's;
* **it learned the axis**: at zeta=0.6 its loss from its *own* zeta=1.0 must be at most half the
  baseline's loss from the baseline's;
* **monotone**: the loss must not decrease as the plant sharpens;
* the band between the two is a **no decision** -- the pre-registration says so, and a verdict script is
  where that has to be enforced rather than remembered.

Exit code 0 = pass, 1 = fail, 2 = no decision (rerun with a second seed), 3 = inputs missing.

Numbers, not opinions: this reads the same ``hits_per_episode`` sums the plan quotes, and it refuses to
invent a baseline -- if the committed sweep is absent it stops instead of comparing against a guess.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

SPINS = ("spin_0_rad_s", "spin_5_rad_s", "spin_10_rad_s", "spin_15_rad_s", "spin_20_rad_s")
ZETAS = ("1.0", "0.8", "0.6", "0.5", "0.4")
CLEAN_REGRESSION_BUDGET = 0.5          # section 1c: the clean line may not give up more than this


def sweep_totals(report: Path) -> tuple[float, float]:
    """(policy total, delta-zero total) hits per episode over the five spin rows."""

    payload = json.loads(report.read_text(encoding="utf8"))
    policy = sum(float(payload["strict"][spin]["policy"]["hits_per_episode"]) for spin in SPINS)
    reference = sum(float(payload["ablation_delta_zero"][spin]["policy_zero_delta"]["hits_per_episode"])
                    for spin in SPINS)
    return policy, reference


def load_sweep(prefix: str, directory: Path) -> dict[str, tuple[float, float]]:
    out = {}
    for zeta in ZETAS:
        path = directory / f"{prefix}_{zeta}.json"
        if not path.exists():
            raise FileNotFoundError(path)
        out[zeta] = sweep_totals(path)
    return out


def judge(baseline: dict, arm: dict) -> dict:
    clean_base, clean_arm = baseline["1.0"][0], arm["1.0"][0]
    loss_base = clean_base - baseline["0.6"][0]
    loss_arm = clean_arm - arm["0.6"][0]
    half = loss_base / 2.0
    return {
        "baseline_clean": clean_base, "arm_clean": clean_arm,
        "clean_regression": clean_base - clean_arm,
        "baseline_loss_at_0.6": loss_base, "arm_loss_at_0.6": loss_arm,
        "half_of_baseline_loss": half,
        "arm_losses": {zeta: clean_arm - arm[zeta][0] for zeta in ZETAS},
        "arm_prediction_error": {zeta: arm[zeta][0] - arm[zeta][1] for zeta in ZETAS},
    }


def verdict(result: dict) -> tuple[str, list[str]]:
    """One of pass / fail / no_decision, plus the reasons."""

    reasons = []
    if result["clean_regression"] > CLEAN_REGRESSION_BUDGET:
        reasons.append(f"clean line gave up {result['clean_regression']:.3f} hits/episode "
                       f"(budget {CLEAN_REGRESSION_BUDGET})")
    losses = [result["arm_losses"][z] for z in ("0.8", "0.6", "0.5", "0.4")]
    if any(b < a - 1e-9 for a, b in zip(losses, losses[1:])):
        reasons.append(f"the loss is not monotone in zeta: {[round(v, 3) for v in losses]}")
    if reasons:
        return "fail", reasons
    if result["arm_loss_at_0.6"] > result["baseline_loss_at_0.6"]:
        return "fail", [f"worse on the shape axis than the delivered arm "
                        f"({result['arm_loss_at_0.6']:.3f} vs {result['baseline_loss_at_0.6']:.3f})"]
    if result["arm_loss_at_0.6"] <= result["half_of_baseline_loss"]:
        return "pass", [f"loss at zeta=0.6 is {result['arm_loss_at_0.6']:.3f}, "
                        f"at most half of the baseline's {result['baseline_loss_at_0.6']:.3f}"]
    return "no_decision", [f"loss at zeta=0.6 is {result['arm_loss_at_0.6']:.3f}, inside the "
                           f"pre-registered band ({result['half_of_baseline_loss']:.3f}, "
                           f"{result['baseline_loss_at_0.6']:.3f}) -- rerun with a second seed"]


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--arm-prefix", required=True, help="e.g. eval_damping_v55")
    ap.add_argument("--baseline-prefix", default="eval_damping")
    ap.add_argument("--dir", default=str(ROOT / "evaluation" / "reports"))
    ap.add_argument("--out", default=None)
    args = ap.parse_args(argv)
    directory = Path(args.dir)
    try:
        baseline = load_sweep(args.baseline_prefix, directory)
        arm = load_sweep(args.arm_prefix, directory)
    except FileNotFoundError as exc:
        print(f"[judge] missing {exc}; run eval_checkpoint.py for the five zetas first")
        return 3
    result = judge(baseline, arm)
    outcome, reasons = verdict(result)
    print(f"[judge] baseline clean {result['baseline_clean']:.3f} | arm clean {result['arm_clean']:.3f}"
          f" | clean regression {result['clean_regression']:+.3f} (budget {CLEAN_REGRESSION_BUDGET})")
    print(f"[judge] loss at zeta=0.6: baseline {result['baseline_loss_at_0.6']:.3f} | "
          f"arm {result['arm_loss_at_0.6']:.3f} | half of baseline {result['half_of_baseline_loss']:.3f}")
    for zeta in ZETAS:
        print(f"[judge]   zeta={zeta:4s} arm total {arm[zeta][0]:7.3f}  loss {result['arm_losses'][zeta]:6.3f}"
              f"  head {result['arm_prediction_error'][zeta]:+6.3f}")
    print(f"[judge] {outcome.upper()}: " + "; ".join(reasons))
    if args.out:
        out = Path(args.out)
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(json.dumps({"arm_prefix": args.arm_prefix,
                                   "baseline_prefix": args.baseline_prefix,
                                   "outcome": outcome, "reasons": reasons, **result},
                                  indent=2) + "\n", encoding="utf8")
        print(f"[judge] wrote {out}")
    return {"pass": 0, "fail": 1, "no_decision": 2}[outcome]


if __name__ == "__main__":
    raise SystemExit(main())
