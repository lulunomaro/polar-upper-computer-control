# Source API correction before implementation qualification

API_PLAN.md's per-genre full-vector widest assumption is not valid: kernel store
filters by color/genre/margin/clipping before execute groups. Preserve that initial
plan as superseded. This revision uses one preflight per ORIGINAL or PROPOSED
non-outpost object (each at most N), not one per full-vector genre. Total original+
proposed <=2N solves per new exposure, explicit solve_calls/elapsed_us are reported.

The actual init retains the shared original widest_index over its ACTUAL filtered
span. lookup verifies every actual object is an exact unique key in the registered
current frame, same genre, and strictly increasing original source index. It then
reads the selected object's immutable call-specific result. No copy of kernel's
filter policy and no approximate identity match. Any unknown/reordered/duplicate
span is sticky fatal once a valid runtime cache has been chosen.

A preflight duplicate/ambiguous/malformed/exception condition makes ready=false.
The wrapper then rejects candidate BEFORE tracker mutation and may run the complete
original current frame with NO cache guard, so its original direct legacy PnP handles
legitimate old behavior. This is cache_unavailable_original_direct, not a successful
cached solve. R0 always uses no cache guard. RI normally exercises the valid original
cache but falls back to original direct before mutation when needed. A late lookup
fault is never labelled a successful rollback and must prevent fire/normal stdout.

R0/RI successful init logging uses a new p4_init_full_state event with initialized
state/P/Q/R/camera/observable fields. Do not call old full_state_trace for this purpose:
its addition.armors fields can be uninitialized at first init. Mark those unavailable,
without writing artificial zeros into the live model for logging.

Actual header API is p4_init_cache.hpp: prepare(...,Policy::Legacy/P4),
RuntimeGuard(cache,expectedFrame), lookup(...), guard.fatal()/reason()/state().
RuntimeGuard must be checked before tracker mutation as well as after execute.
No cache lookup allocates memory or throws across RobotModel::init noexcept.
