"""Rebuild the original frozen research packet into a NEW directory. No actor execution."""
from pathlib import Path
import hashlib,json,sys,shutil
root=Path(__file__).resolve().parent
sha=lambda b:hashlib.sha256(b).hexdigest()
def safe(base,name):
 p=Path(name)
 if p.is_absolute()or '..'in p.parts:raise ValueError('Unsafe manifest path')
 return base/p
if len(sys.argv)!=2:raise SystemExit('Usage: python reassemble.py NEW_EMPTY_OUTPUT_DIRECTORY')
out=Path(sys.argv[1]);out.mkdir(parents=True,exist_ok=True)
if any(out.iterdir()):raise SystemExit('Output directory must be empty')
freeze=json.loads((root/'SOURCE_FREEZE.json').read_text());transport=json.loads((root/'TRANSPORT_MAP.json').read_text());assert sha((root/'SOURCE_FREEZE.json').read_bytes())==transport['original_source_freeze_sha256']
for name,expected in freeze['files'].items():
 dst=safe(out,name);dst.parent.mkdir(parents=True,exist_ok=True)
 if name in transport['files']:
  spec=transport['files'][name];h=hashlib.sha256();size=0
  with dst.open('xb')as stream:
   for part in spec['parts']:
    b=safe(root,part['path']).read_bytes();assert len(b)==part['bytes']and sha(b)==part['sha256'];stream.write(b);h.update(b);size+=len(b)
  assert size==spec['bytes']and h.hexdigest()==expected==spec['sha256']
 else:
  b=safe(root,name).read_bytes();assert sha(b)==expected,name;dst.write_bytes(b)
shutil.copy2(root/'SOURCE_FREEZE.json',out/'SOURCE_FREEZE.json')
print(json.dumps({'status':'PASS_ORIGINAL_FROZEN_PACKET_REASSEMBLED','files':len(freeze['files']),'large_chunked_files':len(transport['files']),'source_freeze_sha256':sha((out/'SOURCE_FREEZE.json').read_bytes())}))
