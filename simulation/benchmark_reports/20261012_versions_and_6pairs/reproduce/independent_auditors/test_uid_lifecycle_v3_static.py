"""In-memory-only fault injection for the static-scene extension.
Usage: python3 test_uid_lifecycle_v3_static.py BASELINE_WITH_STATIC_CONTACT [OTHER_EPISODE...]
No saved episode is modified. All unaltered episode arguments must pass.
"""
import gzip, importlib.util, io, json, sys
from pathlib import Path
import xml.etree.ElementTree as ET
spec=importlib.util.spec_from_file_location('auditor',Path(__file__).with_name('verify_uid_lifecycle_evidence_v3.py'))
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
if len(sys.argv)<2:raise SystemExit(__doc__)
p=Path(sys.argv[1]);open_original=gzip.open;parse_original=ET.parse
files=['launches.json.gz','resolutions.json.gz','contacts.json.gz','referee_events.json.gz']
original={}
for file in files:
    with open_original(p/file,'rt') as f:original[file]=json.load(f)
static_uid=next(e['projectile_uid'] for e in original['referee_events.json.gz'] if e['type']=='impact' and e['target_id'] is None)
static_geom=next(c['geom'] for c in original['contacts.json.gz'] if c['projectile']==static_uid)

def row(data,file,key,uid=static_uid):return next(r for r in data[file] if r.get(key)==uid)
def impact(data):return next(e for e in data['referee_events.json.gz'] if e['type']=='impact' and e['projectile_uid']==static_uid)
def duplicate(d):d['launches.json.gz'].append(dict(d['launches.json.gz'][0]))
def omit_resolution(d):d['resolutions.json.gz'].pop()
def false_credit(d):next(r for r in d['resolutions.json.gz'] if r['hp_removed']>0)['hp_removed']=0

def omit_respawn(d):d['referee_events.json.gz'][:]=[e for e in d['referee_events.json.gz'] if e['type']!='respawn']
def wrong_death(d):next(e for e in d['referee_events.json.gz'] if e['type']=='death')['sim_time']+=.01

def wrong_heat(d):next(e for e in d['referee_events.json.gz'] if e['type']=='fire')['heat']+=1

def wrong_delay(d):d['launches.json.gz'][0]['transport_event']['due_ns']-=1000000

def false_life(d):next(e for e in d['launches.json.gz'] if not e['target_alive'])['target_alive']=True

def static_damage(d):
    impact(d)['valid_damage']=True
    row(d,'contacts.json.gz','projectile')['damage_applied']=True
    r=row(d,'resolutions.json.gz','uid');r.update(valid_damage=True,judge_valid_damage=True,hp_removed=20)
def static_armor(d):
    impact(d).update(armor_id=static_geom,geometric_armor_contact=True)
    row(d,'resolutions.json.gz','uid')['geometric_armor_contact']=True

def static_dynamic_geom(d):
    row(d,'contacts.json.gz','projectile')['geom']='blue_infantry__chassis'
    row(d,'resolutions.json.gz','uid')['geom']='blue_infantry__chassis'
def static_robot_target(d):impact(d)['target_id']='blue_infantry'
def static_unknown_target(d):impact(d)['target_id']='unknown_robot'
def static_wrong_reason(d):impact(d)['reason']='dead_target'
def same(d):pass

cases=[('duplicate launch UID',duplicate,None),('missing resolution',omit_resolution,None),
       ('erased real damage',false_credit,None),('missing respawn',omit_respawn,None),
       ('moved death',wrong_death,None),('wrong heat',wrong_heat,None),
       ('wrong fire delay',wrong_delay,None),('false launch life',false_life,None),
       ('static contact credited damage consistently',static_damage,None),
       ('static contact claims armor',static_armor,None),
       ('dynamic robot geom disguised as targetless',static_dynamic_geom,None),
       ('static floor disguised as robot target',static_robot_target,None),
       ('unknown target',static_unknown_target,None),('static reason changed',static_wrong_reason,None),
       ('scene floor made dynamic',same,'dynamic'),('scene floor removed',same,'remove')]
results=[]
for name,mutate,scene_change in cases:
    data=json.loads(json.dumps(original));mutate(data)
    def fake_open(path,*a,**kw):
        path=Path(path)
        if path.parent==p and path.name in data:return io.StringIO(json.dumps(data[path.name]))
        return open_original(path,*a,**kw)
    def fake_parse(path,*a,**kw):
        tree=parse_original(path,*a,**kw)
        if Path(path)==p/'scene.xml' and scene_change:
            root=tree.getroot()
            parent=next(node for node in root.iter() if any(c.tag=='geom' and c.get('name')==static_geom for c in node))
            geom=next(c for c in parent if c.tag=='geom' and c.get('name')==static_geom)
            parent.remove(geom)
            if scene_change=='dynamic':
                body=ET.SubElement(parent,'body',name='in_memory_fault_dynamic_floor');ET.SubElement(body,'joint',type='slide');body.append(geom)
        return tree
    m.gzip.open=fake_open;m.ET.parse=fake_parse
    try:m.audit(p)
    except ValueError as e:results.append({'fault':name,'detected':True,'error':str(e)})
    else:raise AssertionError('Undetected fault: '+name)
    finally:m.gzip.open=open_original;m.ET.parse=parse_original
for path in sys.argv[1:]:m.audit(Path(path))
print(json.dumps({'faults_detected':len(results),'in_memory_fault_tests':results,
                  'unaltered_episodes_passed':len(sys.argv)-1,'original_episode_files_modified':False},ensure_ascii=False,sort_keys=True,indent=2))
