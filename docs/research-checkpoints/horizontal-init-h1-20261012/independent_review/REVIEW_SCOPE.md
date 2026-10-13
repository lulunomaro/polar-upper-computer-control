# H1 independent review: stages retained separately

SOURCE_FOCUS_REVIEW.json is source and one-frame mechanism only. It verifies the
original request and original reset event, actual saved source-PnP equality,
quaternion/horizontal radius reconstruction, all four centers and independent
Brown projection. It does not assume model board0 is a physical label. C++ image
projection is float32; this review reports its ~1.7e-5px difference from an
independent float64 calculation, rather than pretending bitwise pixel equality.

The initial author's focus fixture used INFANTRY_4 (underlying8) instead of stored
raw genre4. Both select the same small-plate geometry, but complete input identity
requires the separately sealed rev02 fixture, which this final review uses. The
initial fixture and failure history remain untouched. The two RobotModel objects
were not rebuilt for that fixture correction.

All seven isolation streams are separately verified in ISOLATION_REVIEW.json.
Only added init_geometry JSON events are excluded. All 17,507 x21 native responses
and all original JSON event bytes, including full state/P/cache/additions, match
the independent frozen T2 baseline. 6468 pre-run items were rehashed. No actor was
rerun by this reviewer.

The original recorded fixture fails for H1 at its legacy requirement that the old
wrong-sign trajectory must be reproduced (omega<-10 at exposure412500000ns).
H1 reports +12.215590178151519 there, after a170ms internal reinitialization.
This changes the fixture's historical premise; it is neither the original17-check
PASS nor, by itself, proof of worse or improved performance. The original failure
must be retained. Any supplemental continuation has its own diff and qualification.

Review-script development notes: the first independent parser assumed every
stderr line was JSON; the source log also contains diagnostic text. It was fixed
to select JSON-prefixed lines, with the initial script retained. A subsequent
input-shape check used the name genre while the frozen input field is id; corrected
to the actual contract before the final result. No input/author output was edited.

Performance/regression results remain pending until separately reviewed. GT has
not been loaded by the source/focus or isolation review scripts. Their outputs do
not establish closed-loop hit rate, real hardware behavior or superiority to
original NJUST.
