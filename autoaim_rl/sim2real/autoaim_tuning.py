r"""Field tuning: the knobs an operator turns on the robot, without retraining.

Why this file exists
--------------------
The policy is trained against a *distribution* of hardware, and the DR covers the spread.  What no
amount of randomisation can cover is a **constant** offset on one specific robot: the classic case
is a pair of friction wheels (摩擦轮) whose speeds differ slightly, so every ball leaves at a fixed
angle and the group lands to one side.  Randomising more only teaches the policy to expect the
spread; the constant still has to be *trimmed out on the field*, and that is what this module is
for.

Sign conventions (they are the observation's, and they matter):

* yaw is positive to the **left**, pitch is positive **up**
* ``aim_bias_yaw_deg`` / ``aim_bias_pitch_deg`` shift the aim point itself.  If the shots land to
  the **right** of the target, increase ``aim_bias_yaw_deg`` (the chain then aims further left).
  If they land **low**, increase ``aim_bias_pitch_deg``.
* ``lead_time_scale`` scales the predicted flight time.  Shots landing consistently **behind** a
  spinning target want it > 1; shots sailing **past** it want < 1.
* ``fire_angle_tol_deg`` is a hard gate: the trigger is only allowed when the aim error is inside
  it.  Too tight and the robot stops shooting; too loose and every shot is a miss.

Every value is range-checked (``LIMITS``), so a fat-fingered number cannot send the gimbal into a
runaway.  The file is re-read when its mtime changes, so a running node picks changes up within one
control tick.
"""

from __future__ import annotations

import argparse
import json
import math
import os
from dataclasses import asdict, dataclass, fields, replace
from pathlib import Path

DEFAULT_DEPLOYMENT_CONFIG = Path(__file__).resolve().parents[1] / "configs" / "deployment.yaml"

# name -> (lowest safe value, highest safe value).  Anything outside is a mechanism fault and
# should be found in the workshop, not compensated for in software.
LIMITS: dict[str, tuple[float, float]] = {
    # a gate above ~3 rad/s would switch the correction off during real slow spins; 0 disables the rule
    "static_gate_omega_rad_s": (0.0, 3.0),
    "aim_bias_yaw_deg": (-5.0, 5.0),
    "aim_bias_pitch_deg": (-5.0, 5.0),
    "bullet_speed_mps": (10.0, 40.0),
    "lead_time_scale": (0.5, 1.5),
    "policy_rate_scale": (0.2, 1.5),
    "fire_cooldown_s": (0.02, 1.0),
    "fire_angle_tol_deg": (0.2, 10.0),
    "fresh_s": (0.02, 1.0),
    "hold_s": (0.1, 2.0),
    "max_yaw_rate": (0.2, 3.0),
    "max_pitch_rate": (0.2, 2.0),
}


@dataclass(frozen=True)
class FieldTuning:
    """Validated, immutable tuning set.  Use :meth:`apply` to get a changed copy."""

    aim_bias_yaw_deg: float = 0.0
    aim_bias_pitch_deg: float = 0.0
    bullet_speed_mps: float = 25.0
    lead_time_scale: float = 1.0
    policy_rate_scale: float = 1.0
    fire_cooldown_s: float = 0.1
    fire_angle_tol_deg: float = 3.0
    fresh_s: float = 0.2
    hold_s: float = 0.8
    # goal §24's regime rule, the same number the config carries (0 = off).  Measured on the delivered arm
    # in the independent engine: 0.868 -> 0.903 on Static, and every spin row improved too.
    static_gate_omega_rad_s: float = 0.5
    max_yaw_rate: float = 1.5
    max_pitch_rate: float = 0.9

    def __post_init__(self) -> None:
        for f in fields(self):
            value = getattr(self, f.name)
            if not isinstance(value, (int, float)) or isinstance(value, bool):
                raise TypeError(f"{f.name} must be a number")
            if not math.isfinite(float(value)):
                raise ValueError(f"{f.name} must be finite")
            lo, hi = LIMITS[f.name]
            if not lo <= float(value) <= hi:
                raise ValueError(f"{f.name}={value} outside safe range [{lo}, {hi}]")

    def apply(self, **changes: float) -> "FieldTuning":
        unknown = set(changes) - {f.name for f in fields(self)}
        if unknown:
            raise KeyError(f"unknown tuning parameter(s): {sorted(unknown)}")
        return replace(self, **changes)

    def to_dict(self) -> dict:
        return asdict(self)

    @classmethod
    def from_dict(cls, data: dict) -> "FieldTuning":
        known = {f.name for f in fields(cls)}
        return cls(**{k: float(v) for k, v in data.items() if k in known})

    def aim_bias_rad(self) -> tuple[float, float]:
        return math.radians(self.aim_bias_yaw_deg), math.radians(self.aim_bias_pitch_deg)


def deployment_field_tuning(config_path: str | os.PathLike | None = None,
                            ) -> tuple[FieldTuning, Path]:
    """The ``field_tuning`` block of ``configs/deployment.yaml``: its defaults and its file path.

    The yaml has declared ``module``, ``file``, ``hot_reload`` and all eleven defaults since it was
    written, and nothing read them -- the same defect ``deployment/safety.load_limits`` fixed for the
    safety limits ("editing the yaml changed nothing").  Deliberately stdlib-only (PyYAML when
    available, JSON otherwise, exactly like ``common.config``): the NUC copies just this file and
    ``autoaim_pipeline.py`` into ``/tmp/rl_aa/sim2real``, so it cannot import ``common``.
    """

    path = Path(config_path) if config_path is not None else DEFAULT_DEPLOYMENT_CONFIG
    block: dict = {}
    if path.exists():
        text = path.read_text(encoding="utf8")
        try:
            import yaml
            data = yaml.safe_load(text)
        except ImportError:                      # deployment fallback: JSON-compatible YAML
            data = json.loads(text)
        block = dict((data or {}).get("field_tuning") or {})
    defaults = FieldTuning.from_dict(dict(block.get("defaults") or {}))
    return defaults, Path(str(block.get("file") or "autoaim_tuning.json"))
class TuningFile:
    """JSON-backed, hot-reloading store for a :class:`FieldTuning`."""

    def __init__(self, path: str | os.PathLike, default: FieldTuning | None = None) -> None:
        self.path = Path(path)
        self._tuning = default or FieldTuning()
        self._mtime: float | None = None
        if self.path.exists():
            self._load()
        else:
            self.save(self._tuning)

    def _load(self) -> None:
        data = json.loads(self.path.read_text(encoding="utf8"))
        self._tuning = FieldTuning.from_dict(data)
        self._mtime = self.path.stat().st_mtime

    def get(self) -> FieldTuning:
        try:
            mtime = self.path.stat().st_mtime
        except FileNotFoundError:
            return self._tuning
        if self._mtime is None or mtime != self._mtime:
            self._load()                       # someone edited the file while we were running
        return self._tuning

    def save(self, tuning: FieldTuning | None = None) -> FieldTuning:
        tuning = tuning or self._tuning
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.path.write_text(json.dumps(tuning.to_dict(), indent=2) + "\n", encoding="utf8")
        self._tuning = tuning
        self._mtime = self.path.stat().st_mtime
        return tuning

    def set(self, **changes: float) -> FieldTuning:
        """Validate, persist and return the updated tuning (raises before writing if invalid)."""

        return self.save(self.get().apply(**changes))


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="现场调参：读/改 RL 自瞄的部署参数")
    ap.add_argument("--file", default="autoaim_tuning.json", help="tuning JSON (hot-reloaded)")
    ap.add_argument("--set", action="append", default=[], metavar="KEY=VALUE",
                    help="e.g. --set aim_bias_yaw_deg=0.35 (repeatable)")
    ap.add_argument("--show", action="store_true")
    ap.add_argument("--limits", action="store_true", help="print the safe range of every knob")
    args = ap.parse_args(argv)

    store = TuningFile(args.file)
    if args.set:
        changes = {}
        for item in args.set:
            if "=" not in item:
                raise SystemExit(f"--set needs KEY=VALUE, got {item!r}")
            key, _, raw = item.partition("=")
            changes[key.strip()] = float(raw)
        try:
            store.set(**changes)
        except (KeyError, ValueError, TypeError) as exc:
            raise SystemExit(f"拒绝写入：{exc}") from None
    if args.limits:
        for name, (lo, hi) in LIMITS.items():
            print(f"{name:22s} [{lo}, {hi}]")
        return 0
    if args.show or not args.set:
        for key, value in store.get().to_dict().items():
            print(f"{key:22s} {value}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
