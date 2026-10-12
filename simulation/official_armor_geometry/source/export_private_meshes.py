"""Locally tessellate official public STEP for geometric review; never publish meshes."""
from pathlib import Path
import cadquery as cq, json
ROOT=Path(__file__).resolve().parents[1]
shape=cq.importers.importStep(str(ROOT/'private_downloads/AM02_2020.STEP')).val()
solids=shape.Solids();face=solids[1].BoundingBox();origin=(face.xmax,(face.ymin+face.ymax)/2,(face.zmin+face.zmax)/2)
out=ROOT/'private_meshes';out.mkdir(exist_ok=True)
for i,s in enumerate(solids):
 vertices,faces=s.tessellate(.1,.15)
 # Proper rigid transform from CAD (depth,height,lateral) to benchmark (outward,left,up).
 v=[((p.x-origin[0])/1000,-(p.z-origin[2])/1000,(p.y-origin[1])/1000) for p in vertices]
 (out/f'solid_{i:02}.obj').write_text(''.join('v %.12g %.12g %.12g\n'%p for p in v)+''.join('f %d %d %d\n'%(a+1,b+1,c+1) for a,b,c in faces))
 print(i,len(vertices),len(faces))
(ROOT/'private_mesh_manifest.json').write_text(json.dumps(dict(origin_cad_mm=origin,scale=.001,mapping='x=X-Xfront, y=-(Z-Zcenter), z=Y-Ycenter',solids=len(solids)),indent=2))
