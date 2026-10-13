from pathlib import Path
import json,math,numpy as np
O=Path(__file__).resolve().parent;R=O.parent/'autoaim-adjacent-visibility-recovery-v1';x=json.load(open(R/'MECHANISM_234.json'));t=x['transaction'];trial=t['trials'][2];s=np.array(trial['state']);prior=np.array(t['prior_state']);P=np.array(t['prior_covariance']).reshape(11,11);K=np.array(t['K']).reshape(3,3);D=t['D'];cp=np.array(t['camera_p']);w,a,b,c=t['camera_q'];cq=np.array([[1-2*(b*b+c*c),2*(a*b-c*w),2*(a*c+b*w)],[2*(a*b+c*w),1-2*(a*a+c*c),2*(b*c-a*w)],[2*(a*c-b*w),2*(b*c+a*w),1-2*(a*a+b*b)]])
def rz(a):return np.array([[math.cos(a),-math.sin(a),0],[math.sin(a),math.cos(a),0],[0,0,1]])
a=math.pi/12;ry=np.array([[math.cos(a),0,math.sin(a)],[0,1,0],[-math.sin(a),0,math.cos(a)]]);q=rz(s[6]);center=s[:3]+q@np.array([0,-s[9],s[10]]);rot=rz(math.pi/2)@q@ry;v=cp-center;angle=math.degrees(math.acos(np.clip((-rot[:,0])@v/np.linalg.norm(v),-1,1)))
def project(p):
 cr=cq.T@(p-cp);cv=np.array([-cr[1],-cr[2],cr[0]],dtype=np.float32).astype(float);xx,yy=cv[:2]/cv[2];r=xx*xx+yy*yy;k1,k2,p1,p2,k3=D;f=1+k1*r+k2*r*r+k3*r*r*r;return np.array([K[0,0]*(xx*f+2*p1*xx*yy+p2*(r+2*xx*xx))+K[0,2],K[1,1]*(yy*f+p1*(r+2*yy*yy)+2*p2*xx*yy)+K[1,2]],dtype=np.float32).astype(float)
fit=0.;res=[]
for bar in trial['bars']:
 assert bar['id']in[6,7] and bar['accepted'];y=.0675 if bar['id']==6 else-.0675;pred=np.r_[project(center+rot@np.array([0,y,.028])),project(center+rot@np.array([0,y,-.028]))];obs=np.r_[bar['upper'],bar['lower']];r=obs-pred;fit+=r@r/t['R'];res.append(r.tolist())
d=s-prior;d[6]=math.atan2(math.sin(d[6]),math.cos(d[6]));motion=float(d@np.linalg.solve(.5*(P+P.T),d));assert 70<angle<90 and fit>0 and motion>0
out={'status':'PASS_INDEPENDENT_POSTERIOR_GEOMETRY_AND_ORIGINAL_COST_FORMULAS','facing_degrees':angle,'full_visible_threshold_degrees':70,'fit_cost':float(fit),'motion_cost':motion,'residuals_px':res,'admitted_by_registered_rule':False,'scope':'Unadmitted diagnostic costs only; no threshold change or new algorithm result.'};(O/'EXTRA_GEOMETRY_REVIEW.json').write_text(json.dumps(out,indent=2)+'\n');print(json.dumps(out,indent=2))
