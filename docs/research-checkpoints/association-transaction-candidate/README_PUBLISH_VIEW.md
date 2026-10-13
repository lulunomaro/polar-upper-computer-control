# Path-redacted publication view of T1 negative research checkpoint

The T1 candidate is rejected for closed-loop qualification. See README.md and the independent review for the complete positive and negative results.

This directory is an explicit derived publication view. The original experiment and its signed evidence remain unchanged in the private evidence archive. Only the cloud-workspace absolute path prefix in ten machine-specific provenance/log files has been replaced with the logical token `@WORKSPACE@`. Source, tests, algorithm rules, observations-derived numerical results and negative qualification are otherwise unchanged. No raw camera images, actor recordings, executable/object binary or credentials are included.

`PUBLISH_IDENTITY_MAP.json` maps each original file SHA256 to the publication SHA256. Do not validate a redacted file against a signed original digest: the original review signoff binds original artifacts, and this map identifies the exact derivation. Original digests remain intact as references, not as a claim that redacted text is byte-identical.

`@WORKSPACE@` denotes a chosen root containing the separately archived fixed baseline, native dependency objects, configuration, and fixed-input evidence trees. Entries using this token are provenance templates, not directly executable shell commands. The Python build/replay entrypoints resolve their own parent directory and need those original dependency trees and identities to reproduce a run; this publication is not a self-contained machine image. Replace the token with a local authorized root when inspecting an original command. Never obtain dependencies from an untrusted download or claim a replay succeeds from this directory alone.

The original full evidence is held in the user's private Library. Original archive assets are not included; this view is research evidence only and does not authorize production replacement. The original README's reference to recorded absolute identities describes the unchanged original archive; this publication view uses the logical root above.
