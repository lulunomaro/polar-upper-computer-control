#!/usr/bin/env python3
"""Read-only independent audit of saved nominal 17mm benchmark episodes.

Usage: python3 verify_uid_lifecycle_evidence_v3.py EPISODE_DIRECTORY [...]
Does not import benchmark, judge, renderer, model, or actor code; does not read
summary.json. Supports this benchmark's infantry target, no supply presence,
300 initial HP, 20 HP nominal damage, 10 Hz respawn/cooling, 30 s invulnerability.
Static scene contacts are accepted only for XML-verified fixed geoms and must
remain non-armor contacts with zero damage in all records.
Unexpected external HP changes or protocol factors fail explicitly.
"""
from pathlib import Path
import argparse, bisect, collections, gzip, hashlib, json, math
import xml.etree.ElementTree as ET

def require(ok, message):
    if not ok:
        raise ValueError(message)

def unique(rows, key, label):
    result={r[key]:r for r in rows}
    require(len(result)==len(rows),'duplicate '+label)
    return result

def scene_geom_mobility(path):
    """Classify only worldbody geom ancestry; never runs MuJoCo or a renderer."""
    root=ET.parse(path).getroot();world=root.find('worldbody')
    require(world is not None,'scene missing worldbody')
    result={}
    def visit(node,mobile=False):
        if node.tag=='body':
            mobile=mobile or node.get('mocap','false')=='true' or any(c.tag in ('joint','freejoint') for c in node)
        if node.tag=='geom' and node.get('name'):
            name=node.get('name');require(name not in result,'duplicate scene geom name')
            result[name]=bool(mobile)
        for child in node:visit(child,mobile)
    visit(world)
    return result

def audit(path):
    def read(name):
        with gzip.open(path/name,'rt') as f:return json.load(f)
    def lines(name):
        with gzip.open(path/name,'rt') as f:return [json.loads(x) for x in f]
    case=json.loads((path/'case.json').read_text())
    start,end=case['warmup_s'],case['scoring_end_s']
    launch=read('launches.json.gz');resolved=read('resolutions.json.gz')
    contacts=read('contacts.json.gz');events=read('referee_events.json.gz')
    env=lines('environment.jsonl.gz');actors=lines('actor.jsonl.gz')
    L=unique(launch,'uid','launch UID');R=unique(resolved,'uid','resolution UID')
    C=unique(contacts,'projectile','contact UID')
    F=unique([e for e in events if e['type']=='fire'],'projectile_uid','fire UID')
    I=unique([e for e in events if e['type']=='impact'],'projectile_uid','impact UID')
    require(L.keys()==R.keys()==F.keys(),'unsettled, orphan, or unregistered projectile')
    require(C.keys()==I.keys()=={u for u,r in R.items() if r['kind']=='contact'},'contact / impact / resolution UID mismatch')
    require(all(start<=s['time_s']<end for s in launch),'launch outside registered scoring window')
    require(all(e['supply']==[] for e in events if e['type']=='presence'),'unsupported supply healing; audit required')
    allowed_types={'presence','reset','coins_periodic','fire','impact','death','respawn','coins_catchup'}
    require(set(e['type'] for e in events)<=allowed_types,'unsupported judge event')
    mobility=scene_geom_mobility(path/'scene.xml');static_contacts=[]
    for u,s in L.items():
        r,f=R[u],F[u]
        require(abs(s['time_s']-f['sim_time'])<1e-8,u+': launch/fire time')
        require(f['caliber']=='17mm' and f['robot_id']=='red_sentry','unsupported shooter/caliber')
        require(s['time_s']<r['time_s']<=case['settlement_end_s']+1e-8,u+': resolution time')
        require(bool(r['valid_damage'])==(r['hp_removed']>0),u+': credited-damage flag')
        if u in C:
            c,i=C[u],I[u]
            require(i['shooter_id']=='red_sentry' and c['owner']=='red_sentry','unsupported impact shooter')
            require(c['geom'] in mobility,u+': contact geom absent from saved scene')
            if i['target_id'] is None:
                require(not mobility[c['geom']],u+': targetless contact is not a static scene geom')
                require(not c['geom'].startswith(('red_','blue_')),u+': robot geom cannot be a static targetless contact')
                require(i['armor_id'] is None and '__armor_' not in c['geom'],u+': static contact cannot claim armor')
                require(i['reason']=='non_armor_contact',u+': static contact reason')
                require(not i['geometric_armor_contact'] and not r['geometric_armor_contact'],u+': static geometry flag')
                require(not i['valid_damage'] and not c['damage_applied'] and not r['judge_valid_damage'] and not r['valid_damage'] and r['hp_removed']==0,u+': static contact cannot apply damage')
                static_contacts.append({'uid':u,'geom':c['geom'],'impact_s':r['time_s'],'hp_removed':0,'scene_verified_static':True})
            else:
                require(i['target_id']=='blue_infantry',u+': unsupported impact target')
                require(c['geom'].startswith('blue_infantry__') and mobility[c['geom']],u+': robot target / scene geom identity mismatch')
                require(i['armor_id']==(c['geom'] if '__armor_' in c['geom'] else None),u+': armor / scene geom identity mismatch')
            require(abs(c['sim_time']-r['time_s'])<1e-8 and abs(i['sim_time']-r['time_s'])<1e-8,u+': impact timestamp')
            require(c['geom']==r['geom'],u+': geometry identity')
            require(bool(r['judge_valid_damage'])==bool(c['damage_applied'])==bool(i['valid_damage']),u+': judge eligibility flag')
            require(bool(r['geometric_armor_contact'])==bool(i['geometric_armor_contact'])==('__armor_' in c['geom']),u+': armor flag')
        else:
            require(r['hp_removed']==0 and not r['valid_damage'],u+': noncontact damage')
    # Independently rebuild target lifecycle from events, with separate damage
    # and respawn effects. Group same-timestamp contacts using pre-batch life.
    hp=env[0]['target_hp'];require(hp==300,'unsupported initial HP')
    alive=True;invulnerable_until=0.;last_armor={};target_history=[];effects=[];deaths=[];respawns=[];valid=[]
    grouped=collections.defaultdict(list)
    for e in events:
        if e['type'] in ('impact','death','respawn'):grouped[e['sim_time']].append(e)
    for t,group in sorted(grouped.items()):
        # The current log records judge ticks (and hence respawn) before hits.
        for e in group:
            if e['type']=='respawn':
                require(e['robot_id']=='blue_infantry' and not alive and hp==0,'invalid respawn state')
                require(e['hp']==60 and e['weak'] is True,'unexpected respawn amount')
                require(deaths and t+1e-8>=deaths[-1]['respawn_at'],'early respawn')
                hp=e['hp'];alive=True;invulnerable_until=t+30
                respawns.append(dict(e));effects.append({'time_s':t,'kind':'respawn_restore','delta_hp':60})
        batch_alive=alive;batch_hp=hp;pending=0
        for e in sorted([e for e in group if e['type']=='impact'],key=lambda e:e['projectile_uid']):
            u=e['projectile_uid'];r=R[u];c=C[u];armor=e['armor_id']
            reason=None
            if not armor:reason='non_armor_contact'
            elif not batch_alive:reason='dead_target'
            elif invulnerable_until>t:reason='invulnerable_target'
            elif not math.isfinite(c['normal_speed']) or c['normal_speed']<=12:reason='normal_speed_below_strict_threshold'
            elif t-last_armor.get(armor,-math.inf)<.05-1e-9:reason='armor_debounce'
            accepted=reason is None
            require(e['reason']==reason and bool(e['valid_damage'])==accepted,u+': eligibility/reason reconstruction')
            credit=min(max(0,batch_hp-pending),20) if accepted else 0
            require(r['hp_removed']==credit,u+': actual HP credit')
            if accepted:last_armor[armor]=t
            if credit:
                pending+=credit
                valid.append({'uid':u,'launch_s':L[u]['time_s'],'impact_s':r['time_s'],'hp_removed':credit})
                effects.append({'time_s':r['time_s'],'kind':'projectile_damage','uid':u,'delta_hp':-credit})
        hp-=pending
        batch_deaths=[e for e in group if e['type']=='death']
        if batch_alive and hp==0:
            require(len(batch_deaths)==1,'missing or repeated death')
            require(batch_deaths[0]['robot_id']=='blue_infantry','unexpected death robot')
            deaths.append(dict(batch_deaths[0]));alive=False
        else:require(not batch_deaths,'death without zero HP')
        target_history.append({'time_s':t,'hp':hp,'alive':alive,'invulnerable_until':invulnerable_until})
    # Check every stored target observation and every launch-time target state.
    times=[x['time_s'] for x in target_history]
    def state_at(t):
        k=bisect.bisect_right(times,t+1e-9)-1
        return target_history[k] if k>=0 else {'hp':300,'alive':True,'invulnerable_until':0}
    for e in env:
        s=state_at(e['time_s'])
        require(e['target_hp']==s['hp'] and e['target_alive']==s['alive'] and abs(e['target_invulnerable_until']-s['invulnerable_until'])<1e-8,'environment lifecycle mismatch at '+str(e['time_s']))
    for l in launch:
        s=state_at(l['time_s'])
        require(l['target_hp']==s['hp'] and l['target_alive']==s['alive'] and l['target_invulnerable']==(s['invulnerable_until']>l['time_s']),l['uid']+': launch target state')
    hp_changes=[{'time_s':b['time_s'],'old_hp':a['target_hp'],'new_hp':b['target_hp'],'delta_hp':b['target_hp']-a['target_hp']}
                for a,b in zip(env,env[1:]) if a['target_hp']!=b['target_hp']]
    # Verify heat separately. These are physics-step fire attempts, not bullets.
    heat_audit=None
    if (path/'fire_attempts.json.gz').exists():
        attempts=read('fire_attempts.json.gz');transport=read('fire_transport.json.gz')
        A=unique([a for a in attempts if a['launched']],'uid','successful feeder UID')
        require(A.keys()==L.keys(),'successful feeder and launch mismatch')
        heat=0.;ammo=750;locked=False;cool_tick=0;last_fire_ns=None;lock_intervals=[];active_lock=None;max_heat=0
        stream=[(round(a['time_s']*1e9),0,a) for a in actors]+[(a['time_ns'],1,a) for a in attempts]
        ready_rejected=0
        for ns,kind,a in sorted(stream,key=lambda x:(x[0],x[1])):
            target_tick=ns//100000000
            while cool_tick<target_tick:
                cool_tick+=1;heat=max(0.,heat-3)
                if heat==0 and locked:
                    locked=False
                    lock_intervals.append({'start_s':active_lock,'end_s':cool_tick/10});active_lock=None
            if kind==0:
                require(a['own']['hp']==400,'unsupported shooter HP change')
                require(a['own']['ammo']==ammo and abs(a['own']['heat']-heat)<1e-8,'actor heat/ammo ledger mismatch at '+str(ns/1e9))
                continue
            require(a['applied_level'] is True,'fire attempt while applied level false')
            ready=last_fire_ns is None or ns-last_fire_ns>=50000000
            require(a['feeder_ready']==ready,'feeder 20 Hz bound mismatch')
            if not ready:
                require(a['referee_allowed'] is None and not a['launched'],'referee called before feeder ready')
                continue
            allowed=not locked and ammo>0
            require(a['referee_allowed']==allowed and a['launched']==allowed,'heat/ammo eligibility mismatch')
            if not allowed:ready_rejected+=1;continue
            uid=a['uid'];l=L[uid];f=F[uid]
            require(l['launch_ns']==ns,'feeder launch timestamp mismatch')
            ev=l['transport_event'];require(ev['level'] is True,'launch lacks true delayed event')
            require(ev['due_ns']-ev['decision_ns']==40000000 and ev['release_ns']==ev['due_ns'],'not exact 40 ms fire transport')
            require(ns>=ev['release_ns'],'shot before delayed release')
            expected=[case['dr']['speed_mps']*x+y for x,y in zip(l['muzzle_axis_world'],l['muzzle_velocity_world_mps'])]
            require(max(abs(x-y) for x,y in zip(expected,l['launch_velocity_world_mps']))<1e-8,'launch velocity factor mismatch')
            require(case['dr']['speed_mps']<=25,'unsupported speed lock')
            heat+=10;ammo-=1;last_fire_ns=ns;max_heat=max(max_heat,heat)
            if heat>260 and not locked:locked=True;active_lock=ns/1e9
            require(heat<360,'unsupported permanent overheat')
            require(abs(f['heat']-heat)<1e-8 and f['ammo']==ammo,'fire heat/ammo record mismatch')
        if locked:lock_intervals.append({'start_s':active_lock,'end_s':None})
        require(transport[-1]['pending_count']==0 and not transport[-1]['applied_level'],'pending delayed fire at end')
        heat_audit={'physics_step_attempts':len(attempts),'successful_launches':len(A),'feeder_not_ready':sum(not a['feeder_ready'] for a in attempts),
                    'feeder_ready_referee_rejected':ready_rejected,'rejection_reason_independently_reconstructed':('heat_lock' if ready_rejected else None),
                    'max_postshot_heat':max_heat,'heat_limit':260,'cooling_heat_units_per_second':30,
                    'lock_intervals':lock_intervals,'final_actor_heat':actors[-1]['own']['heat'],'final_ammo':ammo,
                    'last_transport_pending':transport[-1]['pending_count']}
    first_death=deaths[0]['sim_time'] if deaths else None
    def window(stop):
        us={u for u,l in L.items() if start<=l['time_s']<stop}
        return {'start_s':start,'end_s':stop,'launched':len(us),'resolved':len(us & R.keys()),
                'armor_contacts':sum(R[u]['geometric_armor_contact'] for u in us),
                'effective_hits':sum(R[u]['hp_removed']>0 for u in us),'hp_removed':sum(R[u]['hp_removed'] for u in us),
                'launched_at_dead_target':sum(not L[u]['target_alive'] for u in us),
                'launched_at_invulnerable_target':sum(L[u]['target_invulnerable'] for u in us),
                'impacts_after_window_end':sum(R[u]['time_s']>=stop for u in us),
                'contact_reasons':dict(collections.Counter(I[u]['reason'] or 'valid_damage' for u in sorted(us) if u in I))}
    source_files=['case.json','scene.xml','launches.json.gz','resolutions.json.gz','contacts.json.gz','referee_events.json.gz','environment.jsonl.gz','actor.jsonl.gz']
    for n in ['fire_attempts.json.gz','fire_transport.json.gz']:
        if (path/n).exists():source_files.append(n)
    return {'episode':path.name,'case':case['pair_id'],'status':'independent_saved_record_checks_passed','summary_json_read':False,'static_scene_contacts':static_contacts,
            'scope':'Saved record and declared nominal judge/feeder lifecycle consistency; not physical or perception qualification.',
            'full_window':window(end),'first_life':window(min(end,first_death or end)),
            'first_death_absolute_s':first_death,'first_death_from_scoring_start_s':first_death-start if first_death else None,
            'first_launch_s':min(x['time_s'] for x in launch) if launch else None,
            'first_death_from_first_launch_s':first_death-min(x['time_s'] for x in launch) if first_death and launch else None,
            'deaths':deaths,'respawns':respawns,'hp_changes':hp_changes,'hp_effects':effects,'effective_projectiles':valid,
            'final_target':state_at(env[-1]['time_s']),'environment_rows_verified':len(env),
            'unresolved_UIDs':sorted(L.keys()-R.keys()),'last_resolution_s':max(x['time_s'] for x in resolved) if resolved else None,
            'heat_and_feeder':heat_audit,'file_sha256':{n:hashlib.sha256((path/n).read_bytes()).hexdigest() for n in source_files}}

def main():
    parser=argparse.ArgumentParser();parser.add_argument('episode',nargs='+');args=parser.parse_args()
    print(json.dumps({'schema':'independent-uid-lifecycle-audit-v3','episodes':[audit(Path(x)) for x in args.episode]},ensure_ascii=False,indent=2,sort_keys=True))
if __name__=='__main__':main()
