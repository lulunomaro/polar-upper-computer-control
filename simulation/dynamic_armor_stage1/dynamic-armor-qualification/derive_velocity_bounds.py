#!/usr/bin/env python3
"""Pre-fixed acceleration/chord bounds; no tuning to contact/aim results."""
from pathlib import Path
import argparse,json,math

def case_bound(case, projectile_speed_bound_m_s=250.):
    if not math.isfinite(projectile_speed_bound_m_s) or projectile_speed_bound_m_s<0:
        raise ValueError('Finite nonnegative projectile speed bound required')
    tr=case['trajectory'];dt=.0005;r=.31;radius=.0084
    ell=math.sqrt(.0015**2+.0675**2+.0625**2)+radius
    omega=abs(tr['rotation_rate_bias_rad_s'])+tr['rotation_rate_amplitude_rad_s']
    alpha=tr['rotation_rate_amplitude_rad_s']*2*math.pi*tr['rotation_frequency_hz']
    az=tr['vertical_amplitude_m']*(2*math.pi*tr['vertical_frequency_hz'])**2
    ac=r*(omega*omega+alpha)+az;dv=.5*dt*(ac+alpha*ell)
    dtheta=alpha*dt*dt/8;dc=ac*dt*dt/8;dp=9.81*dt*dt/8
    vmaxcenter=r*omega+tr['vertical_amplitude_m']*2*math.pi*tr['vertical_frequency_hz']
    remainder=(projectile_speed_bound_m_s+vmaxcenter+omega*ell)*dtheta+omega*(dc+dp+radius*dtheta)
    if projectile_speed_bound_m_s<=250 and remainder>.0002:
        raise ValueError('Registered finite-step remainder allowance invalid')
    return dict(pair_id=case['pair_id'],dt_s=dt,radial_mount_max_m=r,surface_lever_bound_m=ell,
        projectile_speed_required_upper_bound_m_s=projectile_speed_bound_m_s,
        omega_bound_rad_s=omega,alpha_bound_rad_s2=alpha,vertical_acceleration_bound_m_s2=az,
        center_acceleration_bound_m_s2=ac,step_mean_surface_velocity_bound_m_s=dv,
        normal_rotation_error_bound_rad=dtheta,center_chord_error_bound_m=dc,
        projectile_chord_error_bound_m=dp,orientation_chord_speed_remainder_bound_m_s=remainder,
        orientation_numerical_allowance_m_s=(.0002 if projectile_speed_bound_m_s<=250 else max(.0002,remainder+.000022524)),
        total_relative_normal_speed_bound_m_s=dv+(.0002 if projectile_speed_bound_m_s<=250 else max(.0002,remainder+.000022524)))

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--plan',type=Path,required=True);p.add_argument('--contacts',type=Path,required=True)
    p.add_argument('--out',type=Path,required=True);a=p.parse_args()
    if a.out.exists():raise SystemExit('Refuse to overwrite velocity bound evidence')
    contacts=json.loads(a.contacts.read_text());rows=[]
    for c in json.loads(a.plan.read_text())['cases']:
        row=case_bound(c)
        vals=[z for z in contacts['contacts'] if z['pair_id']==c['pair_id']]
        row.update(observed_max_normal_speed_error_m_s=max(v['normal_speed_error_m_s'] for v in vals),
            observed_max_contact_time_error_s=max(v['time_error_s'] for v in vals),
            observed_max_discrete_contract_time_error_s=max(v['discrete_endpoint_time_error_s'] for v in vals),
            observed_max_discrete_contract_speed_error_m_s=max(v['discrete_endpoint_normal_speed_error_m_s'] for v in vals))
        rows.append(row)
    report=dict(schema='rmcs-dynamic-relative-contact-speed-bound-v1',rows=rows,derivation={
        'center_acceleration':'Ac <= r_max*(Omega_max^2+alpha_max)+Az_max',
        'mean_velocity':'Mean-to-any-in-step center velocity <= Ac*dt/2; angular velocity times lever <= alpha_max*ell*dt/2',
        'angle_chord_error':'epsilon_theta <= alpha_max*dt^2/8',
        'position_chord_error':'epsilon_center <= Ac*dt^2/8; epsilon_projectile <= g*dt^2/8',
        'remainder':'(V_projectile_max + V_center_max + Omega_max*ell)*epsilon_theta + Omega_max*(epsilon_center+epsilon_projectile+projectile_radius*epsilon_theta)',
        'reported_bound':'(Ac+alpha_max*ell)*dt/2+0.0002 for registered cases and projectile norm speed<=250m/s. The0.0002 covers the calculated worst remainder0.00017747608910209265 plus >=0.00002252391089790735 numerical margin; no dependence on observed residual.',
        'faster_projectile':'If speed norm bound exceeds250m/s, use max(0.0002, calculated_remainder+0.000022524) for allowance; do not claim the fixed250m/s bound applies.'},
        audit_instruction='For each registered contact retain normal_speed,case bound and abs(normal_speed-12m/s)<=bound. Verify projectile norm speed<=250m/s from launch velocity plus gravity times flight duration, or evaluate case_bound with a larger actual conservative speed bound.',
        limitations=['This compares endpoint/interpolated and continuous surface velocity at the same sample time near the same face; it does not guarantee continuous contact existence for grazing/edge paths or universally bound collision time.',
                     'The120 injected diagnostic contacts are not scored source shots. The plant/judge/time step are unchanged.'],
        contact_evidence=str(a.contacts.name))
    a.out.write_text(json.dumps(report,indent=2,sort_keys=True)+'\n')

if __name__=='__main__':main()
