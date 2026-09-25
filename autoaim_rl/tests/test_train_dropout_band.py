"""The twin trainer has to know the *measured* PnP dropout band, and the recipe has to use it.

`configs/domain_randomization.yaml` owns `perception.far_dropout_p`, and it says `measured: 0.0-0.179`
since 2026-09-24 (real archive: 17.9 % of output ticks had no usable target).  The Isaac line reads that
file; the twin trainer never did, so the delivered checkpoints were trained at a fixed 2 % -- measured cost
16.6 % of hits per episode (`evaluation/reports/DROPOUT_SENSITIVITY_20260924.md`).  The trainer now prints
that gap and the retrain recipe has to carry the band; these tests keep both from drifting.
"""

from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
for _p in (ROOT, ROOT / "scripts"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from common.config import load_config                    # noqa: E402
from train_recurrent_ppo import measured_dropout_band    # noqa: E402

RECIPE = ROOT / "docs" / "RETRAIN_RECIPE_20260926.md"


def test_the_trainer_reads_the_band_from_the_shared_config():
    band = load_config("domain_randomization")["perception"]["far_dropout_p"]
    assert band["source"] == "measured", band
    assert tuple(measured_dropout_band()) == (float(band["min"]), float(band["max"]))
    assert 0.0 < float(band["max"]) < 0.5, "the measured dropout upper bound should be plausible"


def test_the_trainer_warns_when_the_band_is_left_off():
    source = (ROOT / "scripts" / "train_recurrent_ppo.py").read_text(encoding="utf8")
    assert "measured_dropout_band()" in source
    assert "--dropout_p_max" in source, "the note has to name the flag that fixes it"
    # the printed number must come from the config: a literal here is exactly how two homes for one number
    # come back
    note = source.split("if float(args.dropout_p_max) <= float(ChainVecCfg().dropout_p):", 1)[1]
    note = note.split("rl = load_config", 1)[0]
    assert "band_hi" in note and "0.179" not in note, note[:400]


def test_the_retrain_recipe_trains_inside_the_measured_band():
    text = RECIPE.read_text(encoding="utf8")
    assert f"--dropout_p_max {measured_dropout_band()[1]:g}" in text, (
        "the recipe must carry the measured band, or the next run repeats the delivered arm's 2 % world")
