"""Label-free full robot geometry metrics. No control/actor imports or side effects."""
import itertools, math
import numpy as np
PERMUTATIONS=np.array(list(itertools.permutations(range(4))),dtype=int)
PITCH=math.pi/12

def planes(centers,angles):
 centers=np.asarray(centers,dtype=float);angles=np.asarray(angles,dtype=float)
 radial=np.column_stack((np.cos(angles),np.sin(angles),np.zeros(4)))
 tangent=np.column_stack((-np.sin(angles),np.cos(angles),np.zeros(4)))
 normal=radial*math.cos(PITCH)+np.array([0,0,math.sin(PITCH)])
 vertical=-radial*math.sin(PITCH)+np.array([0,0,math.cos(PITCH)])
 corners=np.array([centers+s*.0675*tangent+t*.028*vertical for s,t in [(-1,-1),(-1,1),(1,1),(1,-1)]]).transpose(1,0,2)
 return {'centers':centers,'normals':normal,'corners':corners}

def source_geometry(state,horizon=0.,origin=(0.,0.,0.)):
 s=np.asarray(state,dtype=float);origin=np.asarray(origin,dtype=float)
 if s.shape!=(11,) or origin.shape!=(3,) or not np.isfinite(s).all() or not np.isfinite(origin).all() or not math.isfinite(horizon) or horizon<0:raise ValueError('Invalid source state/time/origin')
 center=s[:3]+s[3:6]*horizon+origin;angles=s[6]+s[7]*horizon+np.arange(4)*math.pi/2
 radius=s[[8,9,8,9]];centers=center+np.column_stack((radius*np.cos(angles),radius*np.sin(angles),np.array([0,s[10],0,s[10]])))
 g=planes(centers,angles);g['source_center']=center;return g

def geometry_error(predicted,truth,locked_permutation=None):
 p=np.asarray(predicted['centers']);q=np.asarray(truth['centers'])
 if p.shape!=(4,3) or q.shape!=(4,3) or not all(np.isfinite(np.asarray(g[k])).all() for g in (predicted,truth) for k in ('centers','normals','corners')):raise ValueError('Nonfinite/incomplete geometry')
 d2=np.sum((p[:,None,:]-q[None,:,:])**2,axis=2)
 costs=d2[np.arange(4)[None,:],PERMUTATIONS].sum(axis=1)
 winner=int(np.argmin(costs));perm=PERMUTATIONS[winner] if locked_permutation is None else np.asarray(locked_permutation,dtype=int)
 if sorted(perm.tolist())!=list(range(4)):raise ValueError('Invalid fixed permutation')
 chosen_cost=float(d2[np.arange(4),perm].sum());dist=np.sqrt(d2[np.arange(4),perm]);sortedcost=np.sort(costs)
 corner_hausdorff=[]
 for i,j in enumerate(perm):
  cd=np.linalg.norm(np.asarray(predicted['corners'])[i,:,None,:]-np.asarray(truth['corners'])[j,None,:,:],axis=2)
  corner_hausdorff.append(float(max(cd.min(axis=0).max(),cd.min(axis=1).max())))
 normals=np.degrees(np.arccos(np.clip(np.sum(np.asarray(predicted['normals'])*np.asarray(truth['normals'])[perm],axis=1),-1,1)))
 return {'four_center_rms_m':float(math.sqrt(chosen_cost/4)),'center_hausdorff_m':float(math.sqrt(max(d2.min(axis=0).max(),d2.min(axis=1).max()))),'matched_max_center_m':float(dist.max()),'matched_distances_m':dist.tolist(),'bijection':perm.tolist(),'bijection_cost_gap_m2':float(sortedcost[1]-sortedcost[0]),'exact_tie_permutations':PERMUTATIONS[costs==costs[winner]].tolist(),'outward_normal_error_deg':normals.tolist(),'corner_hausdorff_by_board_m':corner_hausdorff,'mean_center_offset_m':(p.mean(axis=0)-q.mean(axis=0)).tolist()}

def authoritative_lifecycle(events):
 current={};resets=[];inits=[]
 for e in events:
  if e.get('genre')!=4 or e.get('speculative'):continue
  if e['event'] not in ('model_initialization','model_correction_commit') or not e['accepted']:continue
  token=(e['instance_epoch'],e['basis_epoch']);previous=current.get(token[0]);current[token[0]]=token[1]
  row={k:e[k] for k in ('event','control_ns','instance_epoch','basis_epoch','reason','update_count','theta_before','theta_after','omega_before','omega_after')}
  if previous is None:inits.append(row)
  elif token[1]!=previous:resets.append(dict(row,previous_basis=previous))
 return {'first_instances':inits,'authoritative_reinitializations':resets}
