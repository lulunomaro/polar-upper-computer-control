"""The two constants that decide whether a plate counts as measured.

The twin's camera model picks the most face-on plate and calls it visible when its normal faces the
muzzle by at least ``FACING_COS_THRESHOLD`` and it is inside ``MAX_PLATE_RANGE_M``.  The robot-side
adaptor has to make the *same* decision from the tracker's geometry (``deployment/njust_frame.py``),
and if the two disagree the policy sees a differently-populated observation than it trained on -- the
class of defect that ended the NUC trial.  They were literals inside ``_sample_measurement``; they live
here so both sides read one definition.
"""

from __future__ import annotations

FACING_COS_THRESHOLD = 0.3
MAX_PLATE_RANGE_M = 12.0
