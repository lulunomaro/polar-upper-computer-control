"""What task was this checkpoint trained on?  Ask the file, not the runner (goal 0.15).

Measured 2026-09-25: the delivered checkpoint carried only the PPO hyper-parameters -- no base lead, no
distance buckets, no dropout -- while every evaluation entry point takes those as command-line arguments.
Scoring a ring-track-trained actor on the ring base was therefore a silent, plausible-looking mistake that
cost hours of wrong conclusions (the section 22 table, the eval bundle and the difference report all had it at
once).  ``PPO.save`` now records the environment configuration it trained with, and the evaluation entry
points refuse a base that disagrees with it.

A checkpoint written before this change has no ``task`` block: ``verify_task`` then *warns* instead of
refusing, because refusing would make every archived arm unevaluable -- but the warning names the file and
says the base cannot be verified, so the number cannot quietly be read as verified either.
"""

from __future__ import annotations

import sys
from typing import Any


def task_of(payload: dict) -> dict | None:
    """The environment configuration recorded in a checkpoint, or ``None`` for a pre-2026-09-25 one."""

    task = payload.get("task")
    return task if isinstance(task, dict) and task else None


def verify_task(payload: dict, base_lead: str, *, stream=sys.stdout) -> bool:
    """Check the requested base against the checkpoint's own record.  Returns whether it was verified.

    Raises ``SystemExit`` when the file says otherwise -- that is the case worth stopping for, because a
    mismatch is not a preference, it is a different task.
    """

    checkpoint = str(payload.get("checkpoint", "")) or "this checkpoint"
    task = task_of(payload)
    if task is None:
        print(f"[task] {checkpoint} records no task identity (pre-2026-09-25 file): the base you passed "
              f"({base_lead}) cannot be verified against training", file=stream)
        return False
    trained = str(task.get("base_lead", "?"))
    if trained != str(base_lead):
        raise SystemExit(
            f"[task] refusing to score: the checkpoint was trained with base_lead={trained!r} but the "
            f"evaluation was asked for base_lead={base_lead!r}.  The actor emits a residual on top of that "
            f"base, so this would score a different task (see ENGINE_DIFFERENCE_20260925.md).")
    print(f"[task] base_lead {trained!r} matches the checkpoint's recorded task", file=stream)
    return True
