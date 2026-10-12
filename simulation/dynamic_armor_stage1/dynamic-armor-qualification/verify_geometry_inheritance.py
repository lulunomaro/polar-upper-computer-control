#!/usr/bin/env python3
"""Verify new XML changes are only a lift joint and registered armor offsets."""
from pathlib import Path
import argparse,copy,hashlib,json,sys,xml.etree.ElementTree as ET

def main():
    p=argparse.ArgumentParser();p.add_argument('--base-root',type=Path,required=True);p.add_argument('--plan',type=Path,required=True);p.add_argument('--out',type=Path,required=True);a=p.parse_args()
    if a.out.exists():raise SystemExit('Refuse to overwrite geometry inheritance evidence')
    base=a.base_root.resolve();here=Path(__file__).resolve().parent
    sys.path[:0]=[str(here),str(base),str(base/'vendor')]
    from benchmark.scene import create_scene as base_scene
    from dynamic_revision.scene import create_scene as dynamic_scene
    from dynamic_revision.motion import PLATE_LABELS
    report=dict(schema='rmcs-dynamic-xml-change-boundary-v1',status='PASS',cases=[])
    for case in json.loads(a.plan.read_text())['cases']:
        original,*_=base_scene(case);modified,*_=dynamic_scene(case)
        b=ET.fromstring(original);d=ET.fromstring(modified)
        target=d.find('.//body[@name="blue_infantry__robot"]')
        lift=target.find('joint[@name="blue_infantry__base_z"]')
        assert lift is not None
        target.remove(lift)
        offsets=[]
        for i,label in enumerate(PLATE_LABELS):
            name='blue_infantry__visual_'+label
            bb=b.find(f'.//body[@name="{name}"]');db=d.find(f'.//body[@name="{name}"]')
            old=list(map(float,bb.get('pos').split()));new=list(map(float,db.get('pos').split()))
            assert old[:2]==new[:2] and abs(new[2]-old[2]-case['trajectory']['plate_height_offsets_m'][i])<1e-16
            offsets.append(dict(label=label,old_local_position_m=old,new_local_position_m=new))
            db.set('pos',bb.get('pos'))
        # Strip ONLY the new joint and normalize ONLY each registered mount
        # position, then require byte-equal canonicalized complete XML. This
        # covers all mesh assets, texture/glyph, material, optics and collision.
        assert ET.tostring(b)==ET.tostring(d)
        report['cases'].append(dict(pair_id=case['pair_id'],
            baseline_xml_sha256=hashlib.sha256(original.encode()).hexdigest(),
            dynamic_xml_sha256=hashlib.sha256(modified.encode()).hexdigest(),
            complete_xml_identical_after_removing_registered_changes=True,
            actual_changes=dict(new_joint=lift.attrib,armor_mount_positions=offsets)))
    report['source_sha256']=hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
    report['plan_sha256']=hashlib.sha256(a.plan.read_bytes()).hexdigest()
    a.out.write_text(json.dumps(report,sort_keys=True,indent=2)+'\n')
    print(json.dumps(dict(status=report['status'],cases=len(report['cases']))))

if __name__=='__main__':main()
