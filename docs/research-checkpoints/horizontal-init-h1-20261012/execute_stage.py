"""Final preflight wrapper; no policy/threshold changes after fixture identity correction."""
from pathlib import Path
import json,hashlib,subprocess,sys
R=Path(__file__).resolve().parent
if len(sys.argv)!=2 or sys.argv[1]not in ('isolation','candidate','fixtures'):raise SystemExit('Choose isolation, candidate or fixtures')
for p,h in json.loads((R/'FOCUS_IDENTITY_AMENDMENT.json').read_text())['files'].items():
 if hashlib.sha256(Path(p).read_bytes()).hexdigest()!=h:raise RuntimeError('Focus amendment drift '+p)
if not json.loads((R/'FOCUS_RESULT_REV02.json').read_text())['passed']:raise RuntimeError('Exact genre fixture failed')
raise SystemExit(subprocess.run([sys.executable,str(R/'run_fixed.py'),sys.argv[1]]).returncode)
