"""Fetch hash-pinned publicly downloadable vendor CAD to a private local cache.

No login, cookies, API keys, third-party proxy or pay service. A failed fetch is
reported; do not bypass access control. CAD/meshes must never be committed.
"""
from pathlib import Path
import argparse,hashlib,json,urllib.request
p=argparse.ArgumentParser();p.add_argument('--directory',type=Path,default=Path(__file__).resolve().parents[1]/'private_downloads');a=p.parse_args();a.directory.mkdir(parents=True,exist_ok=True)
rows=json.loads((Path(__file__).resolve().parents[1]/'official_current_sources.json').read_text())
for row in rows:
 target=a.directory/row['local']
 if target.exists():
  if hashlib.sha256(target.read_bytes()).hexdigest()!=row['sha256']:raise ValueError('Existing cache hash mismatch; refuse overwrite: '+str(target))
  print('verified existing',target.name);continue
 data=urllib.request.urlopen(row['url'],timeout=40).read()
 if len(data)!=row['bytes'] or hashlib.sha256(data).hexdigest()!=row['sha256']:raise ValueError('Official download differs from frozen source; do not silently upgrade')
 with target.open('xb') as f:f.write(data)
 print('downloaded verified',target.name)
# Canonical AM02 filename makes historical two-name equivalence explicit.
src=a.directory/'AM02_hub_2019.STEP';alias=a.directory/'AM02_2020.STEP'
if not alias.exists():
 with alias.open('xb') as f:f.write(src.read_bytes())
elif hashlib.sha256(alias.read_bytes()).hexdigest()!=hashlib.sha256(src.read_bytes()).hexdigest():raise ValueError('AM02 filename aliases differ')
