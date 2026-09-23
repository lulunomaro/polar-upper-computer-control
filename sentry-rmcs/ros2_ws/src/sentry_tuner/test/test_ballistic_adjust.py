import json
import math

import pytest

from sentry_tuner.ballistic_adjust import Adjustment, apply, load, save


def test_offset_is_applied_once_in_degrees():
    yaw, pitch = apply(0.3, -0.1, Adjustment(yaw_deg=1, pitch_deg=2))
    assert yaw == pytest.approx(0.3 + math.radians(1))
    assert pitch == pytest.approx(-0.1 + math.radians(2))


def test_persistence_and_atomic_replacement(tmp_path):
    path = tmp_path / "aim.json"
    assert load(path) == Adjustment()
    save(Adjustment(1, -2, "multi_ekf"), path)
    assert load(path) == Adjustment(1, -2, "multi_ekf")
    save(Adjustment(0.5, 0, "single"), path)
    assert load(path) == Adjustment(0.5, 0, "single")
    assert json.loads(path.read_text())["yaw_deg"] == 0.5


@pytest.mark.parametrize("value", [math.nan, math.inf, 5.01])
def test_rejects_invalid_offsets(value):
    with pytest.raises(ValueError):
        Adjustment(yaw_deg=value).validated()


def test_rejects_invalid_mode(tmp_path):
    with pytest.raises(ValueError):
        save(Adjustment(mode="unsupported"), tmp_path / "aim.json")
