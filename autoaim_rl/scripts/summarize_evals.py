"""Collect every ``eval_*.json`` the acceptance bundle wrote into one comparison table.

    python scripts/summarize_evals.py            # prints to stdout and rewrites reports/EVAL_TABLE.md

One row per checkpoint per scenario, with the two metrics that matter: hit rate (hits/shots) and
damage per episode (hits per 2 s episode), each next to the same checkpoint's delta=0 ablation and,
when the bundle had an ONNX, the MuJoCo columns.  Numbers are copied from the JSONs, never invented;
missing blocks show as "-".
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
REPORTS = ROOT / "evaluation" / "reports"


def _fmt(value, digits: int = 3) -> str:
    return "-" if value is None else f"{value:.{digits}f}"


def load_rows(paths) -> list[dict]:
    rows: list[dict] = []
    for path in sorted(paths):
        payload = json.loads(path.read_text(encoding="utf8"))
        strict = payload.get("strict", {})
        abl = payload.get("ablation_delta_zero", {})
        mujoco = payload.get("mujoco", {})
        for key, row in strict.items():
            zero = abl.get(key, {}).get("policy_zero_delta", {})
            mj = mujoco.get(key, {})
            rows.append({
                "checkpoint": payload.get("checkpoint", path.stem),
                "report": path.stem,
                "scenario": key,
                "policy_hit": row.get("policy", {}).get("mean"),
                "policy_hits_ep": row.get("policy", {}).get("hits_per_episode"),
                "zero_hit": zero.get("mean"),
                "zero_hits_ep": zero.get("hits_per_episode"),
                "B_ring_hit": row.get("B_ring", {}).get("mean"),
                "B_hits_ep": row.get("B_ring", {}).get("hits_per_episode"),
                "Z_hit": row.get("Z_delta0", {}).get("mean"),
                "mujoco_learned": mj.get("learned_fire", {}).get("hit_rate"),
                "mujoco_forced": mj.get("forced_fire", {}).get("hit_rate"),
                "mujoco_delta0": mj.get("delta0", {}).get("hit_rate"),
            })
    return rows


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--pattern", default="eval_*.json")
    ap.add_argument("--out", default=str(REPORTS / "EVAL_TABLE.md"))
    args = ap.parse_args(argv)
    rows = load_rows(REPORTS.glob(args.pattern))
    if not rows:
        print(f"[summary] no files matching {args.pattern} in {REPORTS}")
        return 1
    header = ("| checkpoint | scenario | RL hit | RL hits/ep | Δ=0 hit | Δ=0 hits/ep | B ring | Z(Δ=0, always fire) "
              "| MuJoCo learned | MuJoCo forced | MuJoCo Δ=0 |")
    sep = "|---|---|---|---|---|---|---|---|---|---|---|"
    lines = ["# 验收对照表（scripts/eval_checkpoint.py 产物汇总）", "", header, sep]
    totals: dict[str, dict[str, float]] = {}
    for row in rows:
        lines.append(
            f"| {Path(row['checkpoint']).stem} | {row['scenario']} | {_fmt(row['policy_hit'])} | "
            f"{_fmt(row['policy_hits_ep'], 2)} | {_fmt(row['zero_hit'])} | "
            f"{_fmt(row['zero_hits_ep'], 2)} | {_fmt(row['B_ring_hit'])} | {_fmt(row['Z_hit'])} | "
            f"{_fmt(row['mujoco_learned'])} | {_fmt(row['mujoco_forced'])} | "
            f"{_fmt(row['mujoco_delta0'])} |")
        # key by *report file*, not by checkpoint: several reports can exist for one checkpoint
        # (different base/distribution), and summing across them would double-count
        acc = totals.setdefault(row["report"], {"rl": 0.0, "zero": 0.0})
        acc["rl"] += float(row["policy_hits_ep"] or 0.0)
        acc["zero"] += float(row["zero_hits_ep"] or 0.0)
        if "B_ring_hit" in row and row.get("B_hits_ep") is not None:
            acc["b"] = acc.get("b", 0.0) + float(row["B_hits_ep"])
            acc.setdefault("beaten", 0.0)
            if float(row["policy_hits_ep"] or 0.0) > float(row["B_hits_ep"]):
                acc["beaten"] += 1.0
    lines += ["", "## 五场景合计（命中/回合，越大约好）", "",
              "| 报告 | RL | 同检查点 Δ≡0 | 头贡献 | B | RL−B | 超过 B 的场景 |",
              "|---|---|---|---|---|---|---|"]
    for name, acc in sorted(totals.items()):
        head = acc["rl"] - acc["zero"]
        b = acc.get("b")
        beat = acc.get("beaten")
        lines.append(f"| {name} | {acc['rl']:.2f} | {acc['zero']:.2f} | {head:+.2f} | "
                     f"{'—' if b is None else f'{b:.2f}'} | "
                     f"{'—' if b is None else f'{acc[chr(114)+chr(108)] - b:+.2f}'} | "
                     f"{'—' if beat is None else f'{int(beat)}/5'} |")
    text = "\n".join(lines) + "\n"
    Path(args.out).write_text(text, encoding="utf8")
    print(text)
    print(f"[summary] wrote {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
