#!/usr/bin/env python3
"""CPU-only full-duration trajectory/actual-geometry evidence. Never render/run actors."""
from pathlib import Path
import argparse,gzip,hashlib,json,math,os,sys,time


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()
def write(path,value):Path(path).write_text(json.dumps(value,sort_keys=True,indent=2,allow_nan=False)+'\n')

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--base-root',type=Path,required=True);p.add_argument('--plan',type=Path,required=True)
    p.add_argument('--out',type=Path,required=True);a=p.parse_args()
    base=a.base_root.resolve();here=Path(__file__).resolve().parent
    sys.path[:0]=[str(here),str(base),str(base/'vendor')]
    os.environ.setdefault('OPENBLAS_NUM_THREADS','1')
    import numpy as np
    import mujoco
    from dynamic_revision.scene import create_scene,ROSTER
    from dynamic_revision.plant import DynamicBenchSimulation
    from dynamic_revision.motion import motion_spec,sample_at_ns,PLATE_LABELS,PLATE_YAWS_RAD,STEP_NS,TARGET_ID
    from benchmark.registry import digest
    if a.out.exists():raise SystemExit('Refuse to overwrite evidence directory')
    a.out.mkdir(parents=True)
    plan=json.loads(a.plan.read_text());write(a.out/'REGISTERED_PLAN_COPY.json',plan)
    report=dict(schema='rmcs-dynamic-cpu-qualification-v1',status='running',plan_sha256=sha(a.plan),
        rendered_frames=0,native_actor_runs=0,physics_step_ns=STEP_NS,
        libraries=dict(mujoco=mujoco.__version__,numpy=np.__version__),cases=[])
    source_paths=[*sorted((here/'dynamic_revision').glob('*.py')),Path(__file__),*sorted((here/'tests').glob('*.py'))]
    report['qualification_source_sha256']={str(q.relative_to(here)):sha(q) for q in source_paths}
    report['base_dependencies_sha256']={str(q.relative_to(base)):sha(q) for q in
        [base/'benchmark/scene.py',base/'benchmark/plant.py',base/'benchmark/fire_transport.py',base/'vendor/rm_match/match_engine.py',base/'geometry_revision/nominal_armor.py']}
    write(a.out/'qualification.json',report)
    try:
        for case in plan['cases']:
            raw=dict(case);expected=raw.pop('case_sha256');assert digest(raw)==expected
            cdir=a.out/case['pair_id'];cdir.mkdir();start=time.monotonic()
            xml,spawns,actual,nominal,visual=create_scene(case);(cdir/'scene.xml').write_text(xml)
            sim=DynamicBenchSimulation(render=False,model_xml=xml,roster=ROSTER,spawns=spawns,case=case)
            spec=sim.motion_spec
            row=dict(pair_id=case['pair_id'],case_sha256=expected,scene_sha256=sha(cdir/'scene.xml'),
                steps=round(case['settlement_end_s']*1e9)//STEP_NS,exact_target_endpoints=0,
                maximum_snapshot_residual={},minimum_target_chassis_floor_clearance_m=math.inf,
                physical_plate_chassis_clearance_m=[],inherited_noncolliding_cover_overlap=[],
                reversal_sign_changes=0,angular_rate_range_rad_s=[math.inf,-math.inf],
                lift_range_m=[math.inf,-math.inf],max_theta_step_rad=0.,maximum_adjacent_lift_step_m=0.)
            previous=None
            try:
                # Radial separating-axis certificates are yaw/height invariant.
                chassis=sim.model.geom(TARGET_ID+'__chassis').id
                cc=sim.data.geom_xpos[chassis];cr=sim.data.geom_xmat[chassis].reshape(3,3);ch=sim.model.geom_size[chassis]
                for label,beta in zip(PLATE_LABELS,PLATE_YAWS_RAD):
                    g=sim.model.geom(TARGET_ID+'__armor_'+label).id
                    axis=cr@np.array((math.cos(beta),math.sin(beta),0.))
                    r=sim.data.geom_xmat[g].reshape(3,3);c=sim.data.geom_xpos[g];h=sim.model.geom_size[g]
                    clearance=float((c-cc)@axis-np.abs(r.T@axis)@h-np.abs(cr.T@axis)@ch)
                    assert clearance>0
                    row['physical_plate_chassis_clearance_m'].append(dict(label=label,clearance_m=clearance))
                    body=sim.model.body(TARGET_ID+'__visual_'+label).id
                    for gi in np.flatnonzero(sim.model.geom_bodyid==body):
                        if sim.model.geom_type[gi]!=mujoco.mjtGeom.mjGEOM_MESH:continue
                        mesh=sim.model.geom_dataid[gi]
                        if not sim.model.mesh(mesh).name.endswith('_cover_mesh'):continue
                        first=sim.model.mesh_vertadr[mesh];count=sim.model.mesh_vertnum[mesh]
                        verts=sim.model.mesh_vert[first:first+count]
                        world=sim.data.geom_xpos[gi]+verts@sim.data.geom_xmat[gi].reshape(3,3).T
                        local=(world-cc)@cr
                        inside=np.all(np.abs(local)<ch,axis=1)
                        gap=float(np.min((world-cc)@axis)-np.abs(cr.T@axis)@ch)
                        row['inherited_noncolliding_cover_overlap'].append(dict(label=label,
                            mesh=sim.model.mesh(mesh).name,radial_support_gap_m=gap,
                            vertices_strictly_inside_chassis=int(inside.sum()),
                            contype=int(sim.model.geom_contype[gi]),conaffinity=int(sim.model.geom_conaffinity[gi])))
                with gzip.GzipFile(str(cdir/'actual_motion_snapshots.jsonl.gz'),'wb',mtime=0) as f:
                    for step in range(row['steps']+1):
                        ns=step*STEP_NS
                        assert sim.time_ns==ns and sim.time==ns/1e9
                        expected_state=sample_at_ns(spec,ns)
                        yaw=sim.model.joint(TARGET_ID+'__base_yaw').id;z=sim.model.joint(TARGET_ID+'__base_z').id
                        assert sim.data.qpos[sim.model.jnt_qposadr[yaw]]==expected_state['theta_rad']
                        assert sim.data.qvel[sim.model.jnt_dofadr[yaw]]==expected_state['omega_rad_s']
                        assert sim.data.qpos[sim.model.jnt_qposadr[z]]==expected_state['center_lift_m']
                        assert sim.data.qvel[sim.model.jnt_dofadr[z]]==expected_state['center_vz_m_s']
                        row['exact_target_endpoints']+=1
                        rate=expected_state['omega_rad_s'];lift=expected_state['center_lift_m']
                        row['angular_rate_range_rad_s']=[min(row['angular_rate_range_rad_s'][0],rate),max(row['angular_rate_range_rad_s'][1],rate)]
                        row['lift_range_m']=[min(row['lift_range_m'][0],lift),max(row['lift_range_m'][1],lift)]
                        clearance=float(sim.data.geom_xpos[chassis,2]-sim.model.geom_size[chassis,2])
                        assert clearance>0
                        row['minimum_target_chassis_floor_clearance_m']=min(row['minimum_target_chassis_floor_clearance_m'],clearance)
                        if previous:
                            row['reversal_sign_changes']+=int(rate*previous['omega_rad_s']<0)
                            row['max_theta_step_rad']=max(row['max_theta_step_rad'],abs(expected_state['theta_rad']-previous['theta_rad']))
                            row['maximum_adjacent_lift_step_m']=max(row['maximum_adjacent_lift_step_m'],abs(lift-previous['center_lift_m']))
                        previous=expected_state
                        if step%20==0 or step==row['steps']:
                            snapshot=sim.dynamic_snapshot(ns)
                            for plate in snapshot['plates']:
                                for key,value in plate['max_abs_residual'].items():
                                    row['maximum_snapshot_residual'][key]=max(row['maximum_snapshot_residual'].get(key,0.),value)
                                    assert value<1e-11,(case['pair_id'],step,key,value)
                            f.write((json.dumps(snapshot,sort_keys=True,separators=(',',':'))+'\n').encode())
                        if step<row['steps']:sim.step()
                # Physical target motion continues through all states; no shots or
                # native process is created by this no-render qualification.
                assert not sim.launches and not sim.projectiles and not sim.resolutions
                row.update(status='CPU_TRAJECTORY_AND_ACTUAL_GEOMETRY_PASS',wall_seconds=time.monotonic()-start,
                    snapshot_sha256=sha(cdir/'actual_motion_snapshots.jsonl.gz'))
                write(cdir/'summary.json',row);report['cases'].append(row);write(a.out/'qualification.json',report)
                print(json.dumps(dict(pair_id=row['pair_id'],status=row['status'],wall_seconds=row['wall_seconds'],
                    residual=row['maximum_snapshot_residual'],cover=row['inherited_noncolliding_cover_overlap'])),flush=True)
            finally:sim.close()
        assert report['qualification_source_sha256']=={str(q.relative_to(here)):sha(q) for q in source_paths}
        report['status']='PASS_WITH_INHERITED_VISUAL_COVER_LIMITATION'
        report['limitations']=[
            'No renderer, native actor, detector/PnP or scored closed-loop episode ran in this CPU qualification.',
            'Motion is externally prescribed, including target death/respawn, not torque/drive/terrain dynamics or hardware.',
            'Original noncolliding rear cover mesh has a small visual overlap with the chassis; plate collision boxes remain separated. This inherited v4 geometry was not changed to improve recognition.',
            'Preserved swept collision uses endpoint linear center interpolation and rotation interpolation, not an exact continuous sinusoidal collision root; bounded step approximation is retained.',
            'Only this six-case one-seed first-stage matrix is covered; no uncertainty or generalized performance claim.',
            'Actor packet structure and image-only target information must additionally be audited in the integrated runner.']
        write(a.out/'qualification.json',report)
    except Exception as exc:
        report.update(status='FAILED',failure_type=type(exc).__name__,failure=str(exc))
        write(a.out/'qualification.json',report);raise

if __name__=='__main__':main()
