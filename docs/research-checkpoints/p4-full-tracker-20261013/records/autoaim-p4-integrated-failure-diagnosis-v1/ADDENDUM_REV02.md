# Review correction before descriptive execution

The target omega/association/covariance rows are explicitly genre4. At any control
tick only that genre's transaction/commit is selected; other genre events are
counted separately. The primary initialized-vs-not stratum is likewise genre4.
Any-genre authoritative initialization is additionally preserved on every row.
This avoids attributing a different model's initialization to target omega.

Initial source/analyze.py and PRE_RUN_SEAL203f83ed are retained and were not run.
The active analysis is analyze_rev02.py bound by PRE_RUN_SEAL_REV02.json. No actor
or original evidence is changed. The added tests cover mixed, absent and duplicate
target-genre events. This revision is a parser/stratification identity correction,
not a numerical threshold or selection of favorable data.
