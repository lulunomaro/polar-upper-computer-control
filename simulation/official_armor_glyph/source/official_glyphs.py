"""One frozen official-2025 outline replacement, retaining v3 paint materials."""
from pathlib import Path
import xml.etree.ElementTree as E,hashlib
PROFILE='official_2025_glyphs_mechanical_alignment_v2'
def patch_xml(xml,private_glyph_dir):
 r=E.fromstring(xml);a=r.find('asset');d=Path(private_glyph_dir).resolve()
 if a.find('./mesh[@name="official_2025_numeral3"]') is not None:raise ValueError('Refuse double patch')
 for n in ('numeral3','sentry'):
  f=d/(n+'.obj')
  if not f.is_file():raise FileNotFoundError(f)
  E.SubElement(a,'mesh',name='official_2025_'+n,file=str(f))
 changed=[]
 for b in r.findall('.//body'):
  n=b.get('name','')
  if '__visual_' not in n or n.rsplit('__visual_',1)[-1] not in ('front','left','back','right'):continue
  if not any('_official_solid_' in g.get('name','') for g in b.findall('geom')):raise ValueError('Requires qualified official AM02 shape first')
  paint=[g for g in b.findall('geom') if g.get('material','').endswith('_paint')]
  if len(paint)!=64:raise ValueError('Expected frozen 64-piece generic glyph; do not repatch')
  for g in paint:b.remove(g)
  role='numeral3' if n.startswith('blue_infantry__') else 'sentry' if n.startswith('red_sentry__') else None
  if role is None:raise ValueError('No artwork mapped to this actor')
  E.SubElement(b,'geom',name=n+'_official_glyph',type='mesh',mesh='official_2025_'+role,material=n+'_paint',contype='0',conaffinity='0',mass='0');changed.append(dict(body=n,artwork=role))
 if len(changed)!=8:raise ValueError('Expected eight armor bodies')
 return E.tostring(r,encoding='unicode'),dict(id=PROFILE,changed=changed,mesh_sha256={n:hashlib.sha256((d/(n+'.obj')).read_bytes()).hexdigest() for n in ('numeral3','sentry')},photometry='Paint RGBA/specularity/20um relief unchanged from v3; no real reflectance inference')
