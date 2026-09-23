"""Isaac Lab side of the project (goal §6/§31 Phase 4): the gimbal asset + environments.

⚠️ This package is called ``gimbal_lab`` and **not** ``isaaclab`` on purpose: a directory named
``isaaclab`` inside this project shadows the installed Isaac Lab package as soon as the project
root is on ``sys.path``, and the framework then fails with
``ImportError: cannot import name '_deprioritize_prebundle_paths' from 'isaaclab'``.
"""
