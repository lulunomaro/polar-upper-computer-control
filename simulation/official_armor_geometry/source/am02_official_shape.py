"""Versioned AM02 official shape adapter. Public CAD meshes must remain local.

Only visual geometry changes. Existing collision/mass, cameras, own state, source
algorithms and the generic v3 number decal are preserved. Uniform diffuser
emission is an explicit uncalibrated assumption; this is a shape experiment.
"""
from pathlib import Path
from xml.etree import ElementTree as ET
import hashlib,json
PROFILE_ID='am02_official_hub2019_product2020_shape_v1'
CAD_SHA256='dcc2141c6a2928493f9f95ba00eb103ccd15354433f81b03dbba9f58e92e7e49'

def patch_xml(xml,private_mesh_dir):
    root=ET.fromstring(xml);asset=root.find('asset');meshes=Path(private_mesh_dir).resolve()
    if root.find('./asset/mesh[@name="official_am02_solid_00"]') is not None:raise ValueError('Refuse double patch')
    for i in range(16):
        f=meshes/f'solid_{i:02}.obj'
        if not f.is_file():raise FileNotFoundError(f)
        ET.SubElement(asset,'mesh',name=f'official_am02_solid_{i:02}',file=str(f))
    changed=[];retained=[]
    for body in root.findall('.//body'):
        name=body.get('name','')
        if '__visual_' not in name or name.rsplit('__visual_',1)[-1] not in ('front','left','back','right'):continue
        colliders=[];paint=[]
        for g in list(body.findall('geom')):
            if '__armor_' in g.get('name',''):
                colliders.append(ET.tostring(g,encoding='unicode'));continue
            if g.get('material','').endswith('_paint'):
                paint.append(ET.tostring(g,encoding='unicode'));continue
            body.remove(g)
        if len(colliders)!=1 or len(paint)!=64:raise ValueError('Expected frozen v3 collider and generic paint')
        for i in range(16):
            # Mesh origin is front faceplate bbox center. Original fixture face is x=1.5mm.
            attr=dict(name=f'{name}_official_solid_{i:02}',type='mesh',mesh=f'official_am02_solid_{i:02}',pos='.0015 0 0',contype='0',conaffinity='0',mass='0')
            if i in (2,3):attr['material']=name+'_led'
            elif i==1:attr['material']=name+'_matte'
            elif i>=4:attr['material']=name+'_metal'
            else:attr['rgba']='.035 .037 .04 1'
            ET.SubElement(body,'geom',**attr)
        changed.append(name);retained.append(dict(body=name,collider_xml=colliders[0],paint_geoms=len(paint)))
    if len(changed)!=8:raise ValueError('Expected eight common armor bodies')
    return ET.tostring(root,encoding='unicode'),dict(id=PROFILE_ID,cad_sha256=CAD_SHA256,changed_bodies=changed,retained=retained,lighting='Existing v3 team diffuser material unchanged; applies uniformly to official lens solid, no synthetic bright-core capsule. Uncalibrated emission/opacity.',semantics='CAD face endpoints are geometry references, not verified detector keypoints.',collision='Existing one-box judge collider unchanged; exact concave official contact geometry NOT qualified.',mesh_sha256={f.name:hashlib.sha256(f.read_bytes()).hexdigest() for f in meshes.glob('solid_*.obj')})
