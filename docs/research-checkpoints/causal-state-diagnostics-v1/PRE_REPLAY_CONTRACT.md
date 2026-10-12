# Logging-only diagnosis, bounded pre-replay contract

Baseline RobotModel is the exact source compiled for the frozen T2 object:
4e7ac62e766f2f6b045f7cc94be8bc4c590ca1475d64519d2533a462dc1ef75e.
Only copied RobotModel.cpp and a diagnostic-only header change. Macro default off;
removing all new macro blocks restores the baseline source byte-for-byte.

Build exactly two RobotModel TUs serially, off/on. Reuse the existing numeric
observation wrapper, tracker, T3B fire-horizon and T3B trajectory objects plus all
other original dependencies. This is not a clean build or hardware runtime test.

Replay the first 501 existing control requests (0 through 5 seconds) of the signed
case03 dynamic_combined_079a stream. The prefix is chosen before running to include
the already-known 4.95-second association onset, not to select favorable outcomes.
Use the saved measured armors2d/armors3d observations from its signed numeric trace;
no ground-truth labels or future states are fed to the actor. Restore only the
already-supported time_s, existing original PNG paths and observation_replay
payload. Original PNGs may be decoded by the existing wrapper for dimensions;
detector inference must remain exactly zero. Exposure 0 is already rejected by
the source gate; provide an explicit empty numeric record so it cannot accidentally
fall through to image inference if the gate differs, and require it remains rejected.

Require byte-identical stdout and typed-exact equality of all21 native fields for
all501 requests; zero detector_executed and inference_calls throughout; meaningful
tracking/control output reported without claiming hits. Preserve every stderr,
request and response. Report exact generation/reinit/association events covered;
missing event branches remain unit-only/unqualified.

The old benchmark actors, judge, prediction and fire algorithms are untouched.
No score, hit-rate improvement, model accuracy, real-time throughput, new-platform
performance or universal noninterference follows from this short replay.
