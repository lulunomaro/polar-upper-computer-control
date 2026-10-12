import _paths
from _paths import HERE
import copy,json,math,unittest
import numpy as np
import mujoco
from dynamic_revision.motion import motion_spec,sample_at_ns,plate_states,STEP_NS,TARGET_ID
from dynamic_revision.scene import create_scene,ROSTER,target_command
from dynamic_revision.plant import DynamicBenchSimulation
from benchmark.fire_transport import PlantFireTransport
from rm_match.contracts import Command
from rm_match.match_engine import MatchProjectile
from rm_match.integrations.rmcs_contract import own_state

CASES=json.loads((HERE.parent/'autoaim-dynamic-benchmark-stage1/registration/DYNAMIC_STAGE1_PLAN.json').read_text())['cases']

def simulation(case):
    xml,spawns,*_=create_scene(case)
    return DynamicBenchSimulation(render=False,model_xml=xml,spawns=spawns,roster=ROSTER,case=case)

class DynamicPlantTests(unittest.TestCase):
    def test_actual_geometry_velocity_reset_and_pause(self):
        for c in CASES:
            s=simulation(c)
            try:
                first=s.dynamic_snapshot()
                for _ in range(101):s.step({'blue_infantry':target_command(s,c)})
                for p in s.dynamic_snapshot()['plates']:
                    self.assertLess(max(p['max_abs_residual'].values()),1e-12)
                self.assertEqual(s.time_ns,101*STEP_NS)
                with self.assertRaises(ValueError):s.dynamic_snapshot(s.time_ns+1)
                s.paused=True;s.step();self.assertEqual(s.time_ns,101*STEP_NS)
                s.reset();self.assertEqual(s.time_ns,0);self.assertEqual(s.dynamic_snapshot(),first)
            finally:s.close()

    def test_collision_before_after_are_exact_target_endpoints(self):
        c=CASES[5];s=simulation(c);captured=[]
        from unittest.mock import patch
        from benchmark.plant import BenchSimulation
        def inspect(instance,before,rot0,dt):
            captured.append((before.copy(),rot0.copy(),instance.data.geom_xpos.copy(),instance.data.geom_xmat.copy()))
        try:
            with patch.object(BenchSimulation,'_advance_projectiles',inspect):s.step()
            before,r0,after,r1=captured[0]
            for a,b in zip(plate_states(s.motion_spec,0),plate_states(s.motion_spec,STEP_NS)):
                g=s.model.geom(TARGET_ID+'__armor_'+a['label']).id
                np.testing.assert_allclose(before[g],a['center_world_m'],atol=1e-14)
                np.testing.assert_allclose(after[g],b['center_world_m'],atol=1e-14)
                np.testing.assert_allclose(r0[g].reshape(3,3),a['rotation_world_from_local'],atol=1e-14)
                np.testing.assert_allclose(r1[g].reshape(3,3),b['rotation_world_from_local'],atol=1e-14)
        finally:s.close()

    def test_complete_render_and_collision_body_move_together(self):
        c=CASES[5];s=simulation(c)
        try:
            for p in plate_states(s.motion_spec,0):
                bid=s.model.body(TARGET_ID+'__visual_'+p['label']).id
                geom_ids=np.flatnonzero(s.model.geom_bodyid==bid)
                self.assertGreater(len(geom_ids),20)
                local=[]
                for g in geom_ids:
                    local.append((g,s.data.xmat[bid].reshape(3,3).T@(s.data.geom_xpos[g]-s.data.xpos[bid])))
                s._synchronize_target(1500000000)
                for g,x in local:
                    np.testing.assert_allclose(s.data.geom_xpos[g],s.data.xpos[bid]+s.data.xmat[bid].reshape(3,3)@x,atol=1e-14)
                s._synchronize_target(0)
        finally:s.close()

    def test_target_dead_still_continuous_but_judge_rejects_damage(self):
        c=CASES[5];s=simulation(c)
        try:
            s.judge.robots[TARGET_ID].hp=0
            for _ in range(50):s.step()
            for p in s.dynamic_snapshot()['plates']:self.assertLess(max(p['max_abs_residual'].values()),1e-12)
            self.assertTrue(s.judge.fire('red_sentry','dead_target',s.time,muzzle_speed=22.5))
            self.assertFalse(s.judge.apply_hit('dead_target','red_sentry',TARGET_ID,TARGET_ID+'__armor_front',22.5,s.time))
        finally:s.close()

    def test_own_state_contains_no_target_trajectory(self):
        own=[]
        for c in CASES:
            s=simulation(c)
            try:own.append(own_state(s.observe('red_sentry',include_rgb=False,include_ranges=False)))
            finally:s.close()
        for value in own[1:]:self.assertEqual(value,own[0])
        text=json.dumps(own[0])
        for key in ('trajectory','plate','blue_infantry','target','center_lift'):
            self.assertNotIn(key,text)

    def test_original_40ms_fire_transport_and_unique_uid(self):
        c=CASES[5];s=simulation(c);transport=PlantFireTransport(delay_steps=80)
        try:
            command=Command()
            for step in range(102):
                command,_=transport.apply(s,step,command,scoring=True,decision=(True if step==0 else False if step==20 else None),tracking=(True if step==0 else None))
                s.step({'red_sentry':command})
            self.assertEqual(len(s.launches),1)
            self.assertEqual(s.launches[0]['launch_ns'],40_000_000)
            while s.time_ns<3_101_000_000:s.step({'red_sentry':Command()})
            self.assertEqual([r['uid'] for r in s.resolutions],[s.launches[0]['uid']])
            self.assertFalse(s.projectiles)
        finally:s.close()

    def test_armor_projectile_oracle_and_static_floor_no_damage(self):
        for c in CASES:
            s=simulation(c)
            try:
                for index in range(4):
                    state=plate_states(s.motion_spec,s.time_ns)[index];normal=state['rotation_world_from_local'][:,0]
                    uid=f'oracle:{index}';r=.0084
                    pos=state['center_world_m']+normal*(.0015+r+.003)
                    velocity=state['center_velocity_world_m_s']-22.5*normal
                    self.assertTrue(s.judge.fire('red_sentry',uid,s.time,muzzle_speed=22.5))
                    p=MatchProjectile(uid,'red_sentry','17mm',pos.copy(),velocity.copy(),s.time,r)
                    t0=s.time_ns;s.projectiles.append(p)
                    # Independent continuous analytic moving-plane oracle. The
                    # preserved engine uses endpoint/chord swept OBB geometry.
                    def gap(ns):
                        elapsed=(ns-t0)/1e9
                        pp=pos+velocity*elapsed+np.array([0.,0.,-4.905*elapsed**2])
                        q=plate_states(s.motion_spec,ns)[index]
                        return (pp-q['center_world_m'])@q['rotation_world_from_local'][:,0]-.0015-r
                    lo,hi=t0,t0+STEP_NS
                    self.assertGreater(gap(lo),0);self.assertLess(gap(hi),0)
                    while hi-lo>1:
                        mid=(lo+hi)//2
                        if gap(mid)>0:lo=mid
                        else:hi=mid
                    s.step();event=s.contact_events[-1];resolution=s.resolutions[-1]
                    self.assertEqual(event['geom'],TARGET_ID+'__armor_'+state['label'])
                    self.assertLess(abs(event['sim_time']-hi/1e9),1e-7)
                    self.assertTrue(event['damage_applied']);self.assertEqual(resolution['hp_removed'],20.)
                    hp=s.judge.robots[TARGET_ID].hp
                    self.assertFalse(s.judge.apply_hit(uid,'red_sentry',TARGET_ID,event['geom'],22.5,s.time))
                    self.assertEqual(s.judge.robots[TARGET_ID].hp,hp)
                hp=s.judge.robots[TARGET_ID].hp
                uid='oracle:floor';self.assertTrue(s.judge.fire('red_sentry',uid,s.time,muzzle_speed=22.5))
                s.projectiles.append(MatchProjectile(uid,'red_sentry','17mm',np.array([1.,-1.8,.0114]),np.array([0.,0.,-22.5]),s.time,.0084))
                s.step()
                self.assertEqual(s.contact_events[-1]['geom'],'fixture_floor')
                self.assertFalse(s.contact_events[-1]['damage_applied'])
                self.assertEqual(s.resolutions[-1]['hp_removed'],0.)
                self.assertEqual(s.judge.robots[TARGET_ID].hp,hp)
                self.assertEqual(len(s.resolutions),5);self.assertEqual(len({r['uid'] for r in s.resolutions}),5)
            finally:s.close()

if __name__=='__main__':unittest.main()
