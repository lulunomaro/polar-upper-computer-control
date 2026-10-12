#!/usr/bin/env python3
"""Quantify declared source model versus vacuum plant; neither is ground truth.

Reference: independent RK4 integration with horizontal distance as the
independent variable, with h-halving. Source estimator is represented literally
only for error attribution; it is never used as the reference or oracle.
"""
import math,json,hashlib,argparse
from pathlib import Path
ROOT=Path(__file__).resolve().parent
G=9.81;V=22.5;K=.003

def vacuum(d,pitch):
    t=d/(V*math.cos(pitch));return V*math.sin(pitch)*t-.5*G*t*t,t

def rk4_distance(d,pitch,k,h=.01):
    # y=(height, vx, vz, time), derivative with respect to horizontal x.
    y=[0.,V*math.cos(pitch),V*math.sin(pitch),0.]
    def fun(y):
        z,vx,vz,t=y;v=math.hypot(vx,vz)
        return [vz/vx,-k*v,(-G-k*v*vz)/vx,1/vx]
    def add(y,k,h):return [a+h*b for a,b in zip(y,k)]
    n=math.ceil(d/h);h=d/n
    for _ in range(n):
        a=fun(y);b=fun(add(y,a,h/2));c=fun(add(y,b,h/2));e=fun(add(y,c,h));y=[v+h*(aa+2*bb+2*cc+ee)/6 for v,aa,bb,cc,ee in zip(y,a,b,c,e)]
    return y[0],y[3]

def source_euler(d,pitch,k):
    # Literal exposed public numerical recurrence, including last-step interpolation.
    x=z=t=0.;vx=V*math.cos(pitch);vz=V*math.sin(pitch);dt=.005
    while x<d:
        ox,oz,ot=x,z,t;v=math.hypot(vx,vz);vx-=k*v*vx*dt;vz-=(G+k*v*vz)*dt;x+=vx*dt;z+=vz*dt;t+=dt
        if t>4 or vx<=.1:raise ValueError('Reference range outside estimator contract')
    w=(d-ox)/(x-ox);return oz+w*(z-oz),ot+w*(t-ot)

def row(d,pitch,label):
    vacuum_z,vacuum_t=vacuum(d,pitch);drag_z,drag_t=rk4_distance(d,pitch,K);fine_z,fine_t=rk4_distance(d,pitch,K,.005);euler_z,euler_t=source_euler(d,pitch,K);zero_z,zero_t=rk4_distance(d,pitch,0)
    assert abs(zero_z-vacuum_z)<1e-10 and abs(zero_t-vacuum_t)<1e-11
    assert abs(fine_z-drag_z)<1e-10 and abs(fine_t-drag_t)<1e-11
    return dict(label=label,horizontal_muzzle_distance_m=d,elevation_rad=pitch,vacuum_height_m=vacuum_z,vacuum_time_s=vacuum_t,high_accuracy_drag_height_m=drag_z,high_accuracy_drag_time_s=drag_t,source_euler_height_m=euler_z,source_euler_time_s=euler_t,drag_minus_vacuum_height_mm=1000*(drag_z-vacuum_z),drag_minus_vacuum_time_ms=1000*(drag_t-vacuum_t),source_euler_minus_drag_height_mm=1000*(euler_z-drag_z),source_euler_minus_drag_time_ms=1000*(euler_t-drag_t),source_minus_vacuum_height_mm=1000*(euler_z-vacuum_z),source_minus_vacuum_time_ms=1000*(euler_t-vacuum_t),phase_error_at_4pi_rad=4*math.pi*(euler_t-vacuum_t),rk4_halving_height_error_m=abs(fine_z-drag_z),rk4_halving_time_error_s=abs(fine_t-drag_t))

rows=[row(d,p,f'muzzle_range_{d}_elevation_{p}') for d in [2.5,5.,8.] for p in [-.15,0.,.10]]
# Fixture armor is .31 m forward of target origin and pivot height is .65 m.
# Source aim-solving discrepancies use the SAME physical rotating muzzle in both cases.
fixture=[]
for pivot_range in [2.5,5.,8.]:
    target_horizontal=pivot_range-.31;target_height=-.3
    def solve(model):
        lo,hi=-.39,.45
        for _ in range(60):
            p=(lo+hi)/2;d=target_horizontal-.38*math.cos(p)
            z,t=model(d,p)
            if .38*math.sin(p)+z>target_height:hi=p
            else:lo=p
        p=(lo+hi)/2;d=target_horizontal-.38*math.cos(p);z,t=model(d,p)
        return p,d,t
    exact_p,d0,t0=solve(vacuum);source_p,d1,t1=solve(lambda d,p:source_euler(d,p,K));plant_z,plant_t=vacuum(d1,source_p);drag_p,d2,t2=solve(lambda d,p:rk4_distance(d,p,K))
    fixture.append(dict(target_origin_distance_m=pivot_range,armor_center_distance_from_pivot_m=target_horizontal,exact_vacuum_elevation_rad=exact_p,high_accuracy_drag_elevation_rad=drag_p,source_euler_elevation_rad=source_p,source_minus_exact_elevation_mrad=1000*(source_p-exact_p),muzzle_to_armor_horizontal_m=d1,plant_arrival_time_s=plant_t,source_predicted_time_s=t1,source_minus_plant_time_ms=1000*(t1-plant_t),vacuum_height_error_at_source_aim_mm=1000*(.38*math.sin(source_p)+plant_z-target_height),phase_error_at_4pi_rad=4*math.pi*(t1-plant_t)))

parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--source-root',type=Path,help='Optional headless_rebuild root to verify the two source estimator identities')
args=parser.parse_args()
provenance=json.loads((ROOT/'source_estimator_identity.json').read_text())
if args.source_root:
    for variant in ['candidate','upstream']:
        source=args.source_root/variant/'src/module/fire_control/trajectory_solution.cpp'
        actual=hashlib.sha256(source.read_bytes()).hexdigest()
        if actual!=provenance[variant]['sha256']:raise ValueError('Source estimator identity changed: '+variant)

report={'schema':'independent-drag-contract-quantification-v1','classification':'declared model mismatch, not automatically an environment defect','law':'acceleration = (0, -9.81) - k * norm(velocity) * velocity','k_per_m':K,'units':'k has units 1/m; mass, area, density and Cd cannot be recovered separately','physical_truth_unknown':True,'source_step_s':.005,'source_integrator':'velocity-first semi-implicit Euler; interpolate final x crossing','plant':'no drag, analytic constant-gravity position and velocity updates at 0.5 ms','reference':'Independent x-domain RK4 with 1 cm and 0.5 cm steps; zero-drag cross-check against exact vacuum','source_provenance':provenance,'source_identities_verified_this_run':bool(args.source_root),'direct_launch_comparison':rows,'fixture_same_muzzle_comparison':fixture,'attribution':['The 40 ms fire-delay error is separate and is not included here.','The pivot-to-muzzle offset is included identically for fixture comparisons; muzzle omission by an upstream algorithm is a separate question.','The source numerical error is separated from the physical drag versus vacuum model mismatch.','Source trajectory is not evidence of real projectile drag. No simulator constants or source algorithms are altered.','Fixture comparison solves the exposed source numerical recurrence to a tight root; it does not execute the controller or include its 1 mm stopping threshold, target selection, tracking, 40 ms delay, or sensor error.']}
(ROOT/'results/drag_contract.json').write_text(json.dumps(report,indent=2)+'\n')
for r in fixture:print(json.dumps(r))
