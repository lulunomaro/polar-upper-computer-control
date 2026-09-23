"""Config loading (project goal §36): every important number lives in ``configs/*.yaml``.

No magic numbers scattered through the code.  Deployment may not have PyYAML, so the loader also
accepts JSON files with the same fields.
"""

from __future__ import annotations

import json
from pathlib import Path

HERE = Path(__file__).resolve()
CONFIG_DIR = HERE.parents[2] / "configs"          # .../autoaim_rl/configs

REQUIRED: dict[str, tuple[str, ...]] = {
    "robot": ("gimbal", "dynamics"),
    "camera": ("resolution", "fov_h_deg", "mount_rotation"),
    "ballistic": ("gravity_mps2", "bullet_speed_mps", "solver"),
    "rl": ("algorithm", "num_envs", "learning_rate", "gru_hidden_size", "asymmetric_critic"),
    "reward": ("hit_reward", "miss_penalty", "joint_limit_penalty"),
    "curriculum": ("dr_stages", "target_stages"),
    "domain_randomization": ("perception", "dynamics", "target"),
    "evaluation": ("scenarios", "metrics"),
    "mujoco": ("model", "timestep_s", "policy"),
    "deployment": ("topics", "rates_hz", "safety", "field_tuning"),
}


def load_config(name: str, config_dir: Path | None = None) -> dict:
    """Load ``configs/<name>.yaml`` and check the keys the code relies on."""

    if name not in REQUIRED:
        raise KeyError(f"unknown config {name!r}; known: {sorted(REQUIRED)}")
    path = (config_dir or CONFIG_DIR) / f"{name}.yaml"
    if not path.exists():
        raise FileNotFoundError(path)
    text = path.read_text(encoding="utf8")
    try:
        import yaml

        data = yaml.safe_load(text)
    except ImportError:                                # deployment fallback: JSON-compatible YAML
        data = json.loads(text)
    if not isinstance(data, dict):
        raise ValueError(f"{path} must contain a mapping")
    missing = [key for key in REQUIRED[name] if key not in data]
    if missing:
        raise ValueError(f"{path} is missing required keys: {missing}")
    return data


def load_all(config_dir: Path | None = None) -> dict[str, dict]:
    return {name: load_config(name, config_dir) for name in REQUIRED}
