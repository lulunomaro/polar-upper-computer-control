"""Triangulate local official-outline intermediates; outputs must stay private."""
from pathlib import Path
import cadquery as cq,json,hashlib
R=Path(__file__).resolve().parents[1];O=R/'private_glyph';O.mkdir(exist_ok=True)
for name in ('numeral3','sentry'):
 p=R/'private_outlines'/(name+'.json');polys=json.loads(p.read_text());solids=[]
 def wire(item):return cq.Wire.makePolygon([cq.Vector(.001505,y,z) for y,z in item['yz_m']],close=True)
 for item in polys:
  if item['parent']!=-1:continue
  outer=wire(item);holes=[wire(t) for t in polys if t['parent']==item['index']];solids.append(cq.Solid.extrudeLinear(outer,holes,cq.Vector(.00002,0,0)))
 shape=cq.Compound.makeCompound(solids);v,faces=shape.tessellate(.000025,.1);f=O/(name+'.obj');f.write_text(''.join('v %.12g %.12g %.12g\n'%p.toTuple() for p in v)+''.join('f %d %d %d\n'%(a+1,b+1,c+1) for a,b,c in faces));meta=dict(outline_sha256=hashlib.sha256(p.read_bytes()).hexdigest(),mesh_sha256=hashlib.sha256(f.read_bytes()).hexdigest(),vertices=len(v),triangles=len(faces),solids=len(solids),paint_relief_m=.00002,material='existing frozen v3 paint, not measured official reflectance');(O/(name+'_metadata.json')).write_text(json.dumps(meta,indent=2));print(name,meta)
