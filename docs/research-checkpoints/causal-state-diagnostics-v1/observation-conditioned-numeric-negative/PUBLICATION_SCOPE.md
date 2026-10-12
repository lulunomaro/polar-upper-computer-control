# Publication scope and later terminology clarification

This checkpoint preserves the rejected seven-stream numerical candidate, all frozen source/test/evaluation files, losslessly compressed original logs, and its independent reviews. It changes no production module and establishes no new closed-loop or hardware performance.

`STAGE_BOUNDARY.md` is the historical pre-execution record. The final decision and `independent-review/RESULT_REVIEW.json` describe the completed stage: reversal angular-rate RMSE improves on the stated common subset, but fixed-basis evaluable coverage falls from 2254 to 721, so promotion remains rejected. The other six streams retain the original T2 control outputs.

## Initialization counter terminology

The historical evaluator's `accepted_initializations=1` counts `model_initialization` events only. It does not prove the absence of an internal reinitialization. At control time 8.53 s in the development reversal stream, the actual non-speculative `model_correction_commit` has reason `reinit_zero_accepted_corrections`, basis epoch 2, update count 0 and angular velocity after correction 0. The full committed-state record agrees. The outer tracking bit remains set. This clarification does not alter the frozen scores, excuse the coverage failure, or authorize promotion. The separately preserved initialization clarification contains the exact extraction procedure.

## Lossless restoration

Use ordinary Python with optimization disabled. Do not run `reassemble.py` or the historical assertion-based verification scripts with `-O`, `-OO`, or a nonempty `PYTHONOPTIMIZE`: their original integrity assertions would be disabled. Choose a new empty output directory. `SOURCE_FREEZE.json` identifies the 135 original files; `TRANSPORT_MAP.json` joins the eight larger files from content-addressed chunks. `RAW_GZIP_EQUIVALENCE.json` maps 55 logical JSONL logs to 37 unique gzip payloads. A separate fresh-directory restoration and every original SHA-256 were checked before publication.

This archive is not a standalone source build or a detector rerun. Re-execution requires the exact external source objects, inputs and configuration identities documented by the original seals. Preserve historical outputs and use a new working directory for any new execution.
