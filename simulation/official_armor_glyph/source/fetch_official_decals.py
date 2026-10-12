"""Get public hash-pinned 2025 artwork privately; no credentials or redistribution."""
from pathlib import Path
import urllib.request,hashlib,zipfile,json
R=Path(__file__).resolve().parents[1];O=R/'private_assets';O.mkdir(exist_ok=True);p=O/'RM2025_armor_decals.zip';url='https://bbs-web-static.robomaster.com/bbs-prod/20bad3f6c23b403f8071362184d01f46/RM2025%20%E8%A3%85%E7%94%B2%E8%B4%B4%E7%BA%B8.zip';sha='59a31a28dff4d2a55be95d640e7d6ae8e31ef4e6ae63e0af3d267e8f265bfe35'
if not p.exists():
 data=urllib.request.urlopen(url,timeout=40).read(1024*1024);assert len(data)==154355 and hashlib.sha256(data).hexdigest()==sha,'Unexpected vendor file; stop'
 with p.open('xb') as f:f.write(data)
assert hashlib.sha256(p.read_bytes()).hexdigest()==sha
out=O/'decal_images';out.mkdir(exist_ok=True);z=zipfile.ZipFile(p);expected={'装甲贴纸/3小.jpg':('02.jpg','912789d32ba8435d40780c903ddeffaf705feb9b78074c34622b9eb4a5669c60'),'装甲贴纸/哨兵.jpg':('07.jpg','1e7ec4a2bac31a297f804f3c76deaf8fe49787f46eb9e6de8f340a20ef08c25f')}
for i in z.infolist():
 name=i.filename.encode('cp437').decode('gbk')
 if name not in expected:continue
 fname,sha=expected[name];data=z.read(i);assert hashlib.sha256(data).hexdigest()==sha;target=out/fname
 if target.exists():assert target.read_bytes()==data,'Existing private artwork differs'
 else:
  with target.open('xb') as f:f.write(data)
print('Verified two private official-2025 artwork inputs; keep files outside Git.')
