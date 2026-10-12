# Portable replay entry, work-in-progress checkpoint

The relative workspace/runtime resolver and fail-closed hash/dry-run entry are implemented. This checkpoint is NOT qualified for replay: INPUT_MANIFEST.json, the full dependency catalog, relocation/negative tests and a user-facing run guide remain unfinished. The opt-in replay path has not been executed or independently reviewed. No actor, ONNX weight, runtime library, image, credential or Library identifier is included.

Work is paused for the requested diagnosis of T3B's newly observed reversal closed-loop regression. Original T2/T3 evidence and actors are unchanged. Resume by constructing a separately versioned relative manifest from the existing fixed archives, verifying all hashes in two fresh relocated directories, and rejecting missing/wrong/escaping paths without actor execution. Source publication is a preservation checkpoint only.
