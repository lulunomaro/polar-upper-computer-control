"""Batch arithmetic behind C1, and why "just use more environments" is not a free speed-up.

policies/ppo.py builds RolloutBuffer(cfg.rollout_length, env.num_envs, ...) and rollout_length comes only
from configs/rl.yaml (24) -- the training CLI does not expose it.  So every training run so far has been
24 x 256 = 6144 transitions per update, which is why the device crossover measured at ~2048 environments
cannot be collected for free: 2048 x 24 is an 8x batch AND 8x the data, while holding the batch at 6144
with 2048 environments requires rollout_length = 3, i.e. cutting the GRU BPTT horizon from 24 steps (0.24 s)
to 3 (0.03 s).  Both are semantic changes.

What IS free is the device: at 256 environments CPU measured 1.9x faster than CUDA, and all 76 recorded
training runs used cuda.
"""

from __future__ import annotations

import json
import glob
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from common.config import load_config                                    # noqa: E402
from policies.ppo import PpoCfg                                          # noqa: E402


def test_the_rollout_length_comes_from_the_config_not_the_cli():
    assert int(load_config("rl")["rollout_length"]) == 24
    assert PpoCfg().rollout_length == 24


def test_every_recorded_run_used_the_same_environment_count():
    """No arm has ever trained at a different batch, so C1 has no existing control to compare against."""

    counts = set()
    for path in glob.glob(str(ROOT / "evaluation" / "reports" / "rl_train_*.json")):
        try:
            counts.add(json.loads(Path(path).read_text(encoding="utf8")).get("num_envs"))
        except Exception:                                   # noqa: BLE001
            continue
    assert counts == {256}, counts


def test_the_batch_arithmetic_that_makes_c1_not_free():
    rollout = int(load_config("rl")["rollout_length"])
    assert rollout * 256 == 6144
    assert rollout * 2048 == 49152                       # 8x the delivered batch
    assert rollout * 2048 == 8 * rollout * 256
    # holding the batch fixed at 2048 environments requires a 3-step horizon
    assert rollout * 256 // 2048 == 3