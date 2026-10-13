"""Deterministic original-request prefixes and one specified missing-frame interval."""
if not __debug__:raise SystemExit('Refuses -O/-OO')
from pathlib import Path
import json,hashlib
R=Path(__file__).resolve().parents[1];W=R.parent;out=R/'evidence/cpu-inputs-001'
if out.exists():raise SystemExit('New directory required')
source=W/'autoaim-angular-continuous-q-candidate-v1/inputs/development03.jsonl'
lines=source.read_bytes().splitlines(keepends=True);prefix=lines[:110];rows=[json.loads(x)for x in prefix]
first=next(i for i,x in enumerate(rows)if x.get('observation_replay',{}).get('armors2d')and x['observation_replay']['exposure_ns']>0)
first_exp=rows[first]['observation_replay']['exposure_ns']
later=next(i for i,x in enumerate(rows)if i>first and 'observation_replay'in x and x['observation_replay']['exposure_ns']-first_exp>250000000)
indices=[0,first,later]
out.mkdir()
(out/'late-fault-prefix.jsonl').write_bytes(b''.join(prefix));(out/'kernel-gap.jsonl').write_bytes(b''.join(lines[i]for i in indices))
files=[source,Path(__file__),out/'late-fault-prefix.jsonl',out/'kernel-gap.jsonl']
(out/'INPUT_SEAL.json').write_text(json.dumps({'rule':'earliest110 full original control requests; gap retains t0, first nonempty positive exposure, then first request whose exposure gap is >250ms. No substitutions if init fails.','gap_indices':indices,'gap_exposure_ns':[rows[i]['observation_replay']['exposure_ns']for i in indices],'files':{str(p.relative_to(W)):hashlib.sha256(p.read_bytes()).hexdigest()for p in files}},indent=2)+'\n')
print(indices,[rows[i]['observation_replay']['exposure_ns']for i in indices])
