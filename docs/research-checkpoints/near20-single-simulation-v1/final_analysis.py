from pathlib import Path
import json,math,os,subprocess,hashlib,re
import numpy as np,cv2
from PIL import Image,ImageDraw,ImageFont
R=Path(__file__).resolve().parent;W=R.parent;B=W/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild';camera=json.loads((R/'RENDER_DETECTION_RESULT.json').read_text())['camera'];K=np.array(camera['K']);D=np.array(camera['distortion']);z=.1955
# Geometric roots of unchanged 10px and 0px image predicates, no inference and no threshold tuning.
def corners(x):
 q=np.array([[x-.0675,-.028,z],[x+.0675,-.028,z],[x+.0675,.028,z],[x-.0675,.028,z]])
 return cv2.projectPoints(q,np.zeros(3),np.zeros(3),K,D)[0].reshape(4,2).astype(np.float32)
def solve(which,target):
 lo,hi=-.08,.08
 for i in range(60):
  m=(lo+hi)/2;v=float(corners(m)[:,0].min()if which=='left'else corners(m)[:,0].max())
  if v<target:lo=m
  else:hi=m
 return (lo+hi)/2
bounds={f'{s}_{margin}':solve(s,margin if s=='left'else 1439-margin)for s in ['left','right']for margin in [0,10]};cases=[];lib=B/'deps';env=dict(os.environ,AUTOAIM_CONFIG=str(R/'config.yaml'),RMCS_HEADLESS_SHARE=str(B/'candidate'),ORT_DISABLE_TELEMETRY='1');env['LD_LIBRARY_PATH']=':'.join(str(lib/x)for x in['usr/lib/x86_64-linux-gnu','openvino_cpp/runtime/lib/intel64','openvino_cpp/runtime/3rdparty/tbb/lib'])
for s in ['left','right']:
 x=(bounds[f'{s}_0']+bounds[f'{s}_10'])/2;req=json.loads((R/'frames/center20.request.jsonl').read_text());req['diagnostic_armors']=[{'genre':4,'color':2,'confidence':.9,'corners':corners(x).tolist()}];name='margin_only_'+s;(R/'exact_geometry'/(name+'.request.jsonl')).write_text(json.dumps(req)+'\n')
 with(R/'exact_geometry'/(name+'.response.jsonl')).open('x')as out,(R/'exact_geometry'/(name+'.stderr.log')).open('x')as err:p=subprocess.run([str(R/'native_single'),str(R/'executor.yaml')],input=json.dumps(req)+'\n',stdout=out,stderr=err,text=True,cwd=R,env=env)
 r=json.loads((R/'exact_geometry'/(name+'.response.jsonl')).read_text());cases.append(dict(name=name,offset_m=x,corners=corners(x).tolist(),response=r));assert r['frame_stats']['rejected_margin']==1 and not r['tracking']
# Raw image content never annotated or modified. Preview alone scales copies and adds exterior captions.
fontpath='/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf';font=ImageFont.truetype(fontpath,23);small=ImageFont.truetype(fontpath,19);preview=Image.new('RGB',(1440,490),(245,245,245));draw=ImageDraw.Draw(preview)
conf=[.0414622687,.269710124,.771843493]
for i,(n,label)in enumerate(zip(['center20','center30','center50'],['20 cm','30 cm','50 cm'])):
 im=Image.open(R/'frames'/(n+'.png'));im=im.resize((480,360),Image.Resampling.LANCZOS);preview.paste(im,(i*480,90));draw.text((i*480+16,10),label,font=font,fill='black');draw.text((i*480+16,44),f'Max confidence: {conf[i]:.5f}',font=small,fill='black');draw.text((i*480+16,455),'Detector: '+('none'if i<2 else'1 -> PnP -> track'),font=small,fill='black')
preview.save(R/'Near20_30_50_compare.png')
exact=json.loads((R/'EXACT_GEOMETRY_RESULT.json').read_text());summary=[]
for name in ['center20','center30','center50']:
 row=next(x for x in exact['cases']if x['name']==name);a=np.array(row['corners']);summary.append({'name':name,'core_projected_width_px':float(np.ptp(a[:,0])),'core_projected_height_px':float(np.ptp(a[:,1])),'input640_width_px':float(np.ptp(a[:,0])*640/1440),'input640_height_px':float(np.ptp(a[:,1])*640/1440),'corners_inside_tracker_margin':row['response']['frame_stats']['accepted2d']==1,'ideal_corner_pnp_pass':row['response']['pose_estimated3d']==1,'ideal_corner_single_track':row['response']['tracking']})
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest();srcs=[B/'candidate/src/module/detector/armor_detection.cpp',B/'candidate/src/module/detector/models/shenzhen.hpp',B/'candidate/src/utility/robot/armor.hpp',B/'candidate/src/kernel/tracker.cpp',B/'candidate/src/kernel/pose_estimator.cpp',B/'candidate/src/utility/math/solve_pnp/pnp_solution.cpp',B/'candidate/src/kernel/command_safety.hpp',B/'candidate/src/kernel/observation_events.hpp',B/'models/shenzhen-0526.onnx']
(R/'FINAL_ANALYSIS.json').open('x').write(json.dumps({'scope':'Seven single raw renders, ten total CPU detector calls (three diagnostic exact repeats), twenty exploratory and fifteen exact independent synthetic-corner native cases. No real hardware or closed loop.','result':'Under this synthetic appearance, first failing stage at centred20/30cm is detector confidence below unchanged .5; .5m passes detector/PnP/single.','input640':{'scaled':[640,480],'padding_bottom':160,'roi_enabled':False,'same_scale_all_distances':True},'distance_summaries':summary,'image_boundary_root_offsets_m':bounds,'margin_only_native_cases':cases,'known_other_failure':'Full valid2D with camera pose +/-60deg in these fixed hypotheses gives PnP0 from original +15deg +/-40 pitch pruning. This is not measured user camera orientation.','unknowns':['Real camera intrinsic calibration resolution/ROI association','Real defocus and exposure/gain','Actual target image and chosen runtime mode','Actual small-gimbal camera/world rotation and axes','Training-set scale distribution and whether synthetic glyph/material domain matches real plate'],'sources':{str(p):sha(p)for p in srcs}},indent=2))
print(json.dumps({'boundary_offsets_m':bounds,'scales':summary},indent=2))
