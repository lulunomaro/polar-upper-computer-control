# Dynamic stage-1 entry source increment

This increment contains only the new preparation, isolated Python launcher, source/runtime freeze, native qualification driver, paired-run driver, complete fire-archive auditor, record-integrity validators and tests. It is intended alongside the separately delivered dynamic fixture source publication. It does not duplicate that publication's six-case plan or dynamic motion/scene/plant modules, and does not include the base simulator, native actor, weights, meshes, original images or execution results.

Cloning this increment does not provide a runnable full benchmark. Supply the separately retained artifacts listed by filename and SHA in ARCHIVE_DEPENDENCIES.json, and the external relative files described in EXTERNAL_FILES.json. The prior portable source/build instructions remain necessary. The preserved full entry archive contains the CPU evidence and original test fixtures omitted here.

Before preparation, restore only these same-named directories from Dynamic_stage1_pre_native_source_protocol_and_CPU_evidence.zip (SHA256 dbbc53459871568938dabceb53d864a0819bf312db7756481858915d4c7c310f):

- autoaim-dynamic-benchmark-stage1/qualification_source
- autoaim-dynamic-benchmark-stage1/cpu_qualification_evidence
- autoaim-dynamic-benchmark-stage1/test_fixtures

Restore registration/CONTACT_VELOCITY_ERROR_BOUNDS.json from the same archive, or copy the separate fixture publication's dynamic-armor-qualification/evidence/contact_velocity_error_bounds_final.json unchanged to that destination. Required SHA256: 6b9f320fb67d2601b2d479efa2a7d87c8ea5cc3f2bf829a55fc04be7831537f0. The six-case plan comes from the separate fixture publication.

Do not restore runtime before prepare_runtime.py: the preparation command creates it and rejects an existing directory. Do not reuse another host's SOURCE_SNAPSHOT, execution lock or native qualification as if locally generated.

Keep the two fixed source workspaces and autoaim-dynamic-benchmark-stage1 as workspace siblings. Run these commands from the stage directory only after its declared external inputs are restored. Never overwrite an earlier run, source snapshot or execution lock.

    python3 prepare_runtime.py --baseline ../autoaim-benchmark-repro-timing-v4 --combined ../autoaim-benchmark-repro-timing-v4-latest
    python3 runtime_entry.py freeze_source_snapshot.py --baseline ../autoaim-benchmark-repro-timing-v4 --combined ../autoaim-benchmark-repro-timing-v4-latest
    python3 runtime_entry.py qualify_native_and_freeze.py --expected-snapshot-sha256 SNAPSHOT_SHA --render-resource-released
    python3 runtime_entry.py run_dynamic_stage1.py --expected-lock-sha256 LOCK_SHA --out FRESH_OUTPUT

The renderer-release flag represents explicit local scheduling permission, not a qualification bypass. Four registered native episodes, complete archives and exact same-source functional repeats are required before a formal execution lock exists. No minimum hit or kill gate is used. A failure stops execution and preserves the evidence.

The source snapshot binds the explicit source/runtime set plus selected virtualenv, interpreter, standard library and installed package files. Python runs isolated, without generated-cache lookup/writes; legacy sourceless bytecode is explicitly hashed. This does not lock the full operating system or hardware. Another host must rebuild and record its own runtime identity; the original host's absolute local identity is not published here.

The fire auditor replays the hash-pinned declared 40 ms pure queue at every 0.5 ms step, including every rejected attempt. It is a complete record-consistency check, not an independently implemented physics model or proof that native inference was reproduced. It supplements the separate PNG/source/provenance, geometry and UID/HP audits. Unsupported pause, own damage/death, terminal or extra safety states are rejected in the registered nominal scope.

The six formal pairs compare only baseline40f7 and combined079a at3.5m with one seed per mechanism. This is a new externally prescribed kinematic fixture, not the old torque-servo v4 protocol, and not a real-hardware or full photometric-DR qualification. Preserve the finite-step collision and inherited non-colliding-cover limitations with results.

One narrow test suite needs only this increment. From its stage directory:

    python3 -B -m unittest discover -s tests -p 'test_contact_sensitivity.py' -v

The full fire suite requires runtime/timing_revision/fire_level_delay.py with SHA256 4d041ff41169c95065343b2d9c2903f0cf410ceb01af53d342797186970d0ac6. Without it, tests fail rather than bypassing the queue.

Full tests after restoring the declared fixtures and runtime:

    runtime/.venv/bin/python -m unittest discover -s tests -v
    runtime/.venv/bin/python -m unittest discover -s fire_archive_review -p 'test_*.py' -v

The fire auditor's optional old-reference tests explicitly skip when those saved episodes are absent. A skip is not a reproduced real-reference pass. No test logs or benchmark scores are part of this source increment.

Known validator boundary: if a scoring-window launch causes the first death only after the scoring window closes, the frozen entry currently compares the unclipped death elapsed time with the correctly censored summary field and stops. Preserve that episode and revise the validator separately; do not change the original score or silently rerun a different case. The source/scoring rule itself is unchanged.
