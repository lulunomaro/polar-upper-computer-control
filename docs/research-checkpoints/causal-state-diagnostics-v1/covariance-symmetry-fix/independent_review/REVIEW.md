# Independent one-line numerical repair qualification

Bounded PASS. Candidate source equals frozen T2 RobotModel bytes with exactly one covariance-average assignment changed to explicit .eval(). All52 build-input hashes checked. Both recorded90-check lifecycle runs passed and binary identities verified; rounding expression microtest already independently reproduced. No production source replaced.

Verified all39 frozen files and seven compressed equivalents against raw-byte hashes, preserving every low-bit difference. Independently recomputed2501 responses each across21 native fields. Numeric baseline has only three explicitly declared protocol differences versus the qualified image capture (identity, detector flag, inference count); remaining18 fields are type/bit exact. Both numeric actors execute zero detector calls.

The patch changes2254 responses only in direction and robot_center floating values. Maximum differences1.7431302395953807e-7 and1.0695725753961938e-6 respectively. All409 shoot-true and2389 tracking-true decisions match at each request, and recorded discrete leaves in3289 paired diagnostics are unchanged. This is not bit-identical output, nor evidence of better actual hits. Full differences and original requests are preserved.

Qualification is one existing T3B measurement trajectory with the shared T2 RobotModel candidate and T3B fire/trajectory objects. It is not a complete T2 image pipeline regression, new closed-loop match, real-time test, full sanitizer run or hardware deployment. No general performance or global non-regression claim. Q, predictor, fire windows, association, camera geometry and hardware settings remain unchanged.
