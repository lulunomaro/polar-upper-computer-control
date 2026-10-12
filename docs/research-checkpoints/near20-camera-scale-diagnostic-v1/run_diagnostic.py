from pathlib import Path
import json,hashlib,os,subprocess,time,re
import cv2,numpy as np
R=Path(__file__).resolve().parent;S=R.parent/'near20-single-simulation-v1';B=R.parent/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild'
plan=json.loads((R/'PREREGISTRATION.json').read_text());sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
assert all(sha(S/k)==v for k,v in plan['source_sha256'].items())
model=B/'models/shenzhen-0526.onnx';assert sha(model)==plan['model_sha256']
assert len(plan['cases'])==plan['inference_budget']==4
libs=B/'deps';env=dict(os.environ,AUTOAIM_CONFIG=str(S/'config.yaml'),RMCS_HEADLESS_SHARE=str(B/'candidate'),ORT_DISABLE_TELEMETRY='1')
env['LD_LIBRARY_PATH']=':'.join(str(libs/x) for x in ['usr/lib/x86_64-linux-gnu','openvino_cpp/runtime/lib/intel64','openvino_cpp/runtime/3rdparty/tbb/lib'])
rows=[]
for c in plan['cases']:
 src=cv2.imread(str(S/'frames'/(c['source']+'.png')));assert src.shape==(1080,1440,3)
 scale=c['scale'];cx,cy=plan['scale_center_source_xy'];M=np.array([[scale,0,(1-scale)*cx],[0,scale,(1-scale)*cy]])
 image=src.copy() if scale==1 else cv2.warpAffine(src,M,(1440,1080),flags=cv2.INTER_LINEAR,borderMode=cv2.BORDER_CONSTANT,borderValue=(0,0,0))
 changed=0
 if c['background']=='gray':
  zeros=np.all(image==0,axis=2).astype(np.uint8);_,labels=cv2.connectedComponents(zeros,connectivity=8)
  touching=np.unique(np.r_[labels[0,:],labels[-1,:],labels[:,0],labels[:,-1]]);touching=touching[touching!=0]
  mask=np.isin(labels,touching);before=image.copy();image[mask]=114;changed=int(mask.sum())
  assert np.array_equal(before[~mask],image[~mask]) and np.all(before[mask]==0)
 path=R/(c['name']+'.diagnostic.png');assert not path.exists();assert cv2.imwrite(str(path),image)
 req=json.loads((S/'frames'/(c['source']+'.request.jsonl')).read_text());req['frame']['image']['path']=str(path);req['detector_only']=True
 request=R/(c['name']+'.request.jsonl');request.open('x').write(json.dumps(req)+'\n')
 start=time.monotonic()
 with request.open() as fi,(R/(c['name']+'.response.jsonl')).open('x') as fo,(R/(c['name']+'.stderr.log')).open('x') as fe:
  result=subprocess.run([str(R/'detector_only'),str(S/'executor.yaml')],stdin=fi,stdout=fo,stderr=fe,cwd=S,env=env,timeout=45)
 response=json.loads((R/(c['name']+'.response.jsonl')).read_text());log=(R/(c['name']+'.stderr.log')).read_text()
 trace=next(line for line in log.splitlines() if line.startswith('[NEAR20_DETECTOR]'))
 data={}
 for key in ['max_conf','min_conf','score_threshold','above_min','nms_kept','top_genre','top_color','scale','roi_x','roi_y']:
  value=re.search(r'(?: |^)'+key+r'=([^ ]+)',trace).group(1);data[key]=float(value) if key in ['max_conf','min_conf','score_threshold','scale','roi_x','roi_y'] else int(value)
 assert result.returncode==0 and response['pnp_executed'] is False and response['tracker_executed'] is False
 assert response['inference_calls']==1 and response['runner_identity']=='rmcs-near20-detector-only-transform-diagnostic-v1'
 row=dict(case=c,diagnostic_image_sha256=sha(path),background_pixels_changed=changed,elapsed_s=time.monotonic()-start,exit=result.returncode,
 detector=data,trace=trace,response=response,not_a_physical_capture=True)
 rows.append(row);print(c['name'],json.dumps(data),flush=True)
assert all(sha(S/k)==v for k,v in plan['source_sha256'].items());assert sha(model)==plan['model_sha256']
(R/'DETECTOR_RESULTS.json').open('x').write(json.dumps(dict(scope=plan['scope'],preregistration_sha256=sha(R/'PREREGISTRATION.json'),
 original_sources_unchanged=True,model_unchanged=True,total_inference_calls=sum(r['response']['inference_calls'] for r in rows),
 pnp_calls=0,tracking_calls=0,cases=rows),indent=2))
