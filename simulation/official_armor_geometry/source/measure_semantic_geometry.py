"""Extract a small factual dimensional record; do not redistribute CAD topology."""
from pathlib import Path
import cadquery as cq,json,hashlib,math
R=Path(__file__).resolve().parents[1];p=R/'private_downloads/AM02_2020.STEP';sha=hashlib.sha256(p.read_bytes()).hexdigest();assert sha=='dcc2141c6a2928493f9f95ba00eb103ccd15354433f81b03dbba9f58e92e7e49'
s=cq.importers.importStep(str(p)).val().Solids();assert len(s)==16
b=s[1].BoundingBox();o=(b.xmax,(b.ymin+b.ymax)/2,(b.zmin+b.zmax)/2)
def bounds(f):
 b=f.BoundingBox();return [b.xmin,b.ymin,b.zmin,b.xmax,b.ymax,b.zmax]
def local(xyz):return [(xyz[0]-o[0])/1000,-(xyz[2]-o[2])/1000,(xyz[1]-o[1])/1000]
a=[]
for i in (2,3):
 lens=s[i];front=max((f for f in lens.Faces() if f.geomType()=='PLANE' and f.normalAt().x>.99999),key=lambda f:f.Center().x);fb=front.BoundingBox();lb=lens.BoundingBox();c=front.Center().toTuple()
 a.append(dict(solid_index=i,front_planar_face_index=lens.Faces().index(front) if front in lens.Faces() else 53,front_face_normal=front.normalAt().toTuple(),front_face_bbox_mm=bounds(front),front_face_bbox_height_mm=fb.ylen,front_face_bbox_width_mm=fb.zlen,front_face_area_mm2=front.Area(),front_face_centroid_cad_mm=c,front_face_centroid_local_m=local(c),whole_part_bbox_height_mm=lb.ylen,whole_part_bbox_width_mm=lb.zlen,frontmost_surface_relative_plate_front_mm=lb.xmax-b.xmax))
r=dict(schema='official-am02-semantic-measurements-v1',cad_sha256=sha,units='millimetres unless explicitly _m',source_axes='CAD X depth/outward, Y height, Z lateral',canonical_transform='x=(X-Xfront)/1000, y=-(Z-Zcenter)/1000, z=(Y-Ycenter)/1000',canonical_origin_cad_mm=o,plate_thickness_mm=b.xlen,plate_height_mm=b.ylen,plate_width_mm=b.zlen,lenses=a,front_face_centroid_lateral_separation_mm=abs(a[0]['front_face_centroid_cad_mm'][2]-a[1]['front_face_centroid_cad_mm'][2]),old_nominal_diffuser_front_relative_plate_mm=5.0,old_minus_official_front_mm=5-a[0]['frontmost_surface_relative_plate_front_mm'],interpretation='Planar front-face metrics and whole-part bbox are distinct. Neither is established as 0526 training label or actual luminous area. Do not replace native 135x56mm PnP points with these metrics.',cad_colors='Contains RGB surface style values, mostly shared by lenses/housing/screws. Not measured albedo, transparency or emission; no optical calibration.')
(R/'semantic_dimensions.json').write_text(json.dumps(r,indent=2));print(json.dumps(r,indent=2))
