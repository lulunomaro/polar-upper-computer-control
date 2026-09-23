"""MuJoCo Sim2Sim for the auto-aim project (goal §20-§22).

⚠️ Named ``simsim_mujoco`` and not ``mujoco`` on purpose: a package directory called ``mujoco``
inside this project shadows the installed ``mujoco`` module as soon as the project root is on
``sys.path``, and the import then fails with ``module 'mujoco' has no attribute 'MjModel'``.
Same trap as ``isaaclab`` earlier in this project.
"""

from .gimbal_model import MuJoCoGimbal  # noqa: F401

__all__ = ["MuJoCoGimbal"]
