"""The retrain recipe's pre-registered verdict, as a gate instead of a paragraph.

`docs/RETRAIN_RECIPE_20260926.md` states four rules a new arm has to satisfy *before* it replaces the
delivered checkpoint.  Prose is fine for writing them down and useless for applying them at 2 a.m., so they
live here as code:

1. every comparable section 22 row inside the configured gap budget, and the Static row's *margin* above
   0.03 (the budget minus |gap|), not merely inside it;
2. the Static row's policy not below its own delta=0 base by more than 0.02;
3. the section 23 OOD sweep inside its budget on every axis;
4. the four spinning rows (5/10/15/20 rad/s) within +-0.03 of the delivered arm's.

    python scripts/check_retrain_acceptance.py --candidate evaluation/reports/sim2sim_acceptance_<tag>.json \
        --ood evaluation/reports/robustness_<tag>.json

Exit code 0 means all four passed.  Running it on the *delivered* artefacts is the honest baseline: it
prints which rules the current delivery already fails (today: rules 2 and 3), so nobody can claim the bar
was invented after the fact.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
for _p in (ROOT, ROOT / "scripts"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from check_ood_budget import evaluate_budget      # noqa: E402
from check_sim2sim_gap import gap_rows            # noqa: E402
from common.config import load_config             # noqa: E402

REPORTS = ROOT / "evaluation" / "reports"
STATIC_MARGIN = 0.03        # rule 1: budget minus |gap| on Static
STATIC_HEAD_FLOOR = -0.02   # rule 2: policy minus its own delta=0 base
SPIN_TOLERANCE = 0.03       # rule 4


def load(path) -> dict:
    return json.loads(Path(path).read_text(encoding="utf8"))


def rule_1_gap(table: dict, budget: float) -> tuple[bool, list]:
    rows = [r for r in gap_rows(table, budget) if r["gap"] is not None]
    out = []
    for row in rows:
        margin = budget - abs(row["gap"])
        floor = STATIC_MARGIN if row["row"] == "Static" else 0.0
        out.append({"row": row["row"], "gap": row["gap"], "margin": margin, "ok": margin > floor,
                    "required_margin": floor})
    return all(r["ok"] for r in out), out


def rule_2_static_head(table: dict) -> tuple[bool, dict]:
    row = table.get("Static")
    if not isinstance(row, dict) or "twin_hit" not in row:
        return False, {"error": "no Static row in the candidate table"}
    head = float(row["twin_hit"]) - float(row["twin_zero_delta"])
    return head >= STATIC_HEAD_FLOOR, {"twin_hit": row["twin_hit"],
                                       "twin_zero_delta": row["twin_zero_delta"], "head": head,
                                       "floor": STATIC_HEAD_FLOOR}


def rule_3_ood(report: dict, budget: float) -> tuple[bool, list]:
    rows = evaluate_budget(report, budget)
    return all(r["within_budget"] for r in rows), rows


def rule_4_spin(table: dict, reference: dict) -> tuple[bool, list]:
    out = []
    for spin in (5.0, 10.0, 15.0, 20.0):
        key = f"{spin:g} rad/s spin"
        cand, ref = table.get(key), reference.get(key)
        if not isinstance(cand, dict) or not isinstance(ref, dict):
            out.append({"row": key, "error": "missing row"})
            continue
        delta = float(cand["twin_hit"]) - float(ref["twin_hit"])
        out.append({"row": key, "candidate": cand["twin_hit"], "reference": ref["twin_hit"],
                    "delta": delta, "ok": abs(delta) <= SPIN_TOLERANCE})
    return all(r.get("ok", False) for r in out), out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--candidate", required=True, help="the candidate's section 22 table JSON")
    ap.add_argument("--reference", default=str(REPORTS / "sim2sim_acceptance_best_actor.json"),
                    help="the delivered arm's table (rule 4 compares against it)")
    ap.add_argument("--ood", required=True, help="the candidate's robustness_report JSON")
    args = ap.parse_args(argv)

    gap_budget = float(load_config("evaluation")["acceptance"]["sim2sim_gap_max"])
    ood_budget = float(load_config("curriculum")["progression"]["ood_degradation_budget"])
    candidate, reference, ood = load(args.candidate), load(args.reference), load(args.ood)

    checks = [("1. section 22 rows and the Static margin", *rule_1_gap(candidate, gap_budget)),
              ("2. Static policy against its own delta=0 base", *rule_2_static_head(candidate)),
              ("3. section 23 OOD budget", *rule_3_ood(ood, ood_budget)),
              ("4. spinning rows against the delivered arm", *rule_4_spin(candidate, reference))]

    verdict = True
    for name, ok, detail in checks:
        print(f"[accept] {name}: {'PASS' if ok else 'FAIL'}")
        if name.startswith("1."):
            for row in detail:
                flag = "ok" if row["ok"] else "OUT"
                print(f"[accept]    {row['row']:24s} gap={row['gap']:+.3f} margin={row['margin']:.3f} "
                      f"(needs > {row['required_margin']:g}) {flag}")
        elif name.startswith("2."):
            print(f"[accept]    twin {detail.get('twin_hit')} vs delta=0 {detail.get('twin_zero_delta')}, "
                  f"head {detail.get('head', float('nan')):+.3f} (needs >= {STATIC_HEAD_FLOOR:g})")
        elif name.startswith("3."):
            for row in detail:
                print(f"[accept]    {row['axis']:24s} drop={row['relative_drop']:6.1%} "
                      f"{'ok' if row['within_budget'] else 'OUT OF BUDGET'}")
        else:
            for row in detail:
                if "error" in row:
                    print(f"[accept]    {row['row']:24s} {row['error']}")
                else:
                    print(f"[accept]    {row['row']:24s} {row['candidate']:.3f} vs "
                          f"{row['reference']:.3f} -> {row['delta']:+.3f}")
        verdict = verdict and ok
    print(f"[accept] verdict: {'ACCEPTED for delivery' if verdict else 'NOT ACCEPTED'}")
    return 0 if verdict else 1


if __name__ == "__main__":
    raise SystemExit(main())
