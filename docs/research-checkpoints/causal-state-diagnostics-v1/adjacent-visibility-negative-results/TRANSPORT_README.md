# Complete failed-rule research packet with lossless log chunks

Three large gzip logs are stored as content-addressed parts under parts/, not as single files at their original paths. TRANSPORT_MAP.json preserves the original paths, byte counts and SHA256. Identical content blocks are shared. SOURCE_FREEZE.json remains the author's original unchanged freeze.

After cloning, run `python reassemble.py NEW_EMPTY_OUTPUT_DIRECTORY` from this checkpoint. It copies each small original frozen file, reconstructs the three gzip logs and verifies all 115 original hashes before reporting success. The output directory must be new/empty. RAW_GZIP_EQUIVALENCE.json then links each compressed log to its original uncompressed hash. This step reconstructs archived evidence only; it does not run a model or simulator and does not supply external weights, libraries or images.

The packet preserves a rejected prospective rule. Candidate behavior was not replayed after the failed development mechanism check; six other isolation streams also remain unrun. Do not infer full regression, production, hardware or hit-rate qualification.
