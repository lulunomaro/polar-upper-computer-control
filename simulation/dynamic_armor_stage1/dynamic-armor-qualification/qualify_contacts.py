#!/usr/bin/env python3
"""Evaluator-only local contact oracles at prescribed phase/zero-crossing states.

These injected test projectiles use truth solely to test the collision plant.
They are never native actor inputs, aim outputs, launched-shot scores or results.
"""
from pathlib import Path
import argparse,gzip,hashlib,json,math,sys


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--base-root',type=Path,required=True);p.add_argument('--plan',type=Path,required=True)
    p.add_argument('--out',type=Path,required=True);a=p.parse_args()
    if a.out.exists():raise SystemExit('Refuse to overwrite contact evidence')
    a.out.mkdir(parents=True)
    here=Path(__file__).resolve().parent;base=a.base_root.resolve()
    sys.path[:0]=[str(here),str(base),str(base/'vendor')]
    import numpy as np
    from dynamic_revision.scene import create_scene,ROSTER
    from dynamic_revision.plant import DynamicBenchSimulation
    from dynamic_revision.motion import motion_spec,plate_states,sample_at_ns,STEP_NS,TARGET_ID
    from rm_match.match_engine import MatchProjectile
    cases=json.loads(a.plan.read_text())['cases'];rows=[];report=dict(status='running',cases=[],contacts=[])
    try:
        for case in cases:
            spec=motion_spec(case)
            # Six distinct points include real forward/backward extrema and
            # zero-rate/high-acceleration instants, rounded onto physics ticks.
            times={0,1_000_000_000,12_345_500_000}
            if spec.rotation_frequency_hz:
                k=2*math.pi*spec.rotation_frequency_hz
                for phase in (2*math.pi,2.5*math.pi,3*math.pi,3.5*math.pi):
                    ns=round((phase-spec.rotation_phase_rad)/k*1e9/STEP_NS)*STEP_NS
                    if ns>=0:times.add(ns)
            xml,spawns,*_=create_scene(case)
            for ns in sorted(times):
                sim=DynamicBenchSimulation(render=False,model_xml=xml,roster=ROSTER,spawns=spawns,case=case)
                try:
                    # Diagnostic setup only. Full path continuity is separately
                    # checked by the no-seek 25.01s full-duration qualifier.
                    sim.physics_step=ns//STEP_NS;sim._synchronize_target(ns);sim.judge.tick(ns/1e9)
                    omega_bound=abs(spec.omega_mean_rad_s)+spec.omega_amplitude_rad_s
                    alpha_bound=spec.omega_amplitude_rad_s*2*math.pi*spec.rotation_frequency_hz
                    az_bound=spec.height_amplitude_m*(2*math.pi*spec.height_frequency_hz)**2
                    center_acceleration_bound=.31*(omega_bound**2+alpha_bound)+az_bound
                    # Endpoint chord velocities sample a step mean, whereas the
                    # analytic oracle samples the instantaneous impact time.
                    # Mean-to-any-in-step difference <= acceleration*dt/2.
                    # Include angular-surface velocity, plus conservative 0.2mm/s
                    # allowance for rotation/chord orientation and ns root errors.
                    surface_radius=math.sqrt(.0015**2+.0675**2+.0625**2)+.0084
                    speed_error_bound=(center_acceleration_bound+alpha_bound*surface_radius)*(STEP_NS/1e9)/2+.0002
                    for index in range(4):
                        t0=sim.time_ns;s0=plate_states(spec,t0)[index];normal=s0['rotation_world_from_local'][:,0]
                        uid=f'contact_oracle:{case["mechanism"]}:{ns}:{index}'
                        pos=s0['center_world_m']+normal*(.0015+.0084+.003)
                        vel=s0['center_velocity_world_m_s']-22.5*normal
                        assert sim.judge.fire('red_sentry',uid,sim.time,muzzle_speed=22.5)
                        sim.projectiles.append(MatchProjectile(uid,'red_sentry','17mm',pos.copy(),vel.copy(),sim.time,.0084))
                        def gap(when):
                            dt=(when-t0)/1e9;plate=plate_states(spec,when)[index]
                            point=pos+vel*dt+np.array((0.,0.,-4.905*dt*dt))
                            return float((point-plate['center_world_m'])@plate['rotation_world_from_local'][:,0]-.0015-.0084)
                        lo,hi=t0,t0+STEP_NS;assert gap(lo)>0 and gap(hi)<0
                        while hi-lo>1:
                            mid=(lo+hi)//2
                            if gap(mid)>0:lo=mid
                            else:hi=mid
                        dt=(hi-t0)/1e9;plate=plate_states(spec,hi)[index]
                        n=plate['rotation_world_from_local'][:,0]
                        point=pos+vel*dt+np.array((0.,0.,-4.905*dt*dt))
                        surface=point-.0084*n
                        pointvel=plate['center_velocity_world_m_s']+np.cross(plate['angular_velocity_world_rad_s'],surface-plate['center_world_m'])
                        expected_speed=float(-(vel+np.array((0.,0.,-9.81*dt))-pointvel)@n)
                        sim.step();event=sim.contact_events[-1];resolution=sim.resolutions[-1]
                        # Independent closed-form interpolation oracle for this
                        # yaw-only family: no calls to engine collision helpers.
                        endstate=plate_states(spec,t0+STEP_NS)[index]
                        theta0=sample_at_ns(spec,t0)['theta_rad']
                        theta1=sample_at_ns(spec,t0+STEP_NS)['theta_rad']
                        delta_theta=theta1-theta0;step_s=STEP_NS/1e9
                        endpos=pos+vel*step_s+np.array((0.,0.,-4.905*step_s**2))
                        def discrete(u):
                            angle=delta_theta*u;co,si=math.cos(angle),math.sin(angle)
                            rotation=np.array(((co,-si,0.),(si,co,0.),(0.,0.,1.)))@s0['rotation_world_from_local']
                            center=s0['center_world_m']+(endstate['center_world_m']-s0['center_world_m'])*u
                            projectile=pos+(endpos-pos)*u
                            return center,rotation,projectile
                        def discrete_gap(u):
                            center,rotation,projectile=discrete(u)
                            return float((projectile-center)@rotation[:,0]-.0015-.0084)
                        left,right=0.,1.
                        for _ in range(60):
                            mid=(left+right)/2
                            if discrete_gap(mid)>0:left=mid
                            else:right=mid
                        discrete_toi_s=t0/1e9+right*step_s
                        u=(event['sim_time']-t0/1e9)/step_s
                        center,rotation,projectile=discrete(u);dn=rotation[:,0]
                        surface=projectile-.0084*dn
                        pointvel=(endstate['center_world_m']-s0['center_world_m'])/step_s+np.cross((0.,0.,delta_theta/step_s),surface-center)
                        discrete_speed=float(-(vel+np.array((0.,0.,-9.81*u*step_s))-pointvel)@dn)
                        row=dict(pair_id=case['pair_id'],setup_time_ns=ns,t0_ns=t0,label=s0['label'],uid=uid,
                            oracle_contact_time_ns=hi,actual_contact_time_s=event['sim_time'],
                            time_error_s=abs(event['sim_time']-hi/1e9),
                            oracle_relative_normal_speed_m_s=expected_speed,
                            actual_relative_normal_speed_m_s=event['normal_speed'],
                            normal_speed_error_m_s=abs(event['normal_speed']-expected_speed),
                            relative_normal_speed_error_bound_m_s=speed_error_bound,
                            discrete_endpoint_oracle_time_s=discrete_toi_s,
                            discrete_endpoint_time_error_s=abs(event['sim_time']-discrete_toi_s),
                            discrete_endpoint_oracle_normal_speed_m_s=discrete_speed,
                            discrete_endpoint_normal_speed_error_m_s=abs(event['normal_speed']-discrete_speed),
                            contact_geom=event['geom'],hp_removed=resolution['hp_removed'])
                        rows.append(row)
                        assert event['geom']==TARGET_ID+'__armor_'+s0['label']
                        assert row['time_error_s']<1e-7,row
                        assert row['discrete_endpoint_time_error_s']<1e-10,row
                        assert row['discrete_endpoint_normal_speed_error_m_s']<2e-8,row
                        assert row['normal_speed_error_m_s']<speed_error_bound,row
                        assert event['damage_applied'] and resolution['hp_removed']==20.,row
                    assert len(sim.resolutions)==4 and len({x['uid'] for x in sim.resolutions})==4
                finally:sim.close()
        report=dict(schema='rmcs-analytic-local-contact-oracle-v1',status='PASS',
            native_actor_runs=0,rendered_frames=0,scored_source_episodes=0,
            setup='Evaluator-only local state initialization at registered phase/zero-crossing states; injected diagnostic projectiles, not source aim or scoring.',
            contacts=rows,contact_count=len(rows),
            max_time_error_s=max(x['time_error_s'] for x in rows),
            max_relative_normal_speed_error_m_s=max(x['normal_speed_error_m_s'] for x in rows),
            max_discrete_endpoint_time_error_s=max(x['discrete_endpoint_time_error_s'] for x in rows),
            max_discrete_endpoint_normal_speed_error_m_s=max(x['discrete_endpoint_normal_speed_error_m_s'] for x in rows),
            plan_sha256=hashlib.sha256(a.plan.read_bytes()).hexdigest(),
            qualification_source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
            limitations=['Normal-incidence local collision tests only; not a detector/aim benchmark or proof for every grazing contact.',
                         'Static-floor zero HP, repeated-UID rejection, original40ms launch and settlement are additionally covered by unit tests.',
                         'The preserved endpoint chord velocity is a step-mean approximation. Contacts within its stated error bound of a referee normal-speed threshold can differ from a continuous-trajectory oracle.'])
    except Exception as exc:
        report=dict(status='FAILED',failure_type=type(exc).__name__,failure=str(exc),contacts=rows)
        raise
    finally:
        (a.out/'contact_oracles.json').write_text(json.dumps(report,sort_keys=True,indent=2,allow_nan=False)+'\n')
    print(json.dumps({k:report[k] for k in ('status','contact_count','max_time_error_s','max_relative_normal_speed_error_m_s','max_discrete_endpoint_time_error_s','max_discrete_endpoint_normal_speed_error_m_s')}))

if __name__=='__main__':main()
