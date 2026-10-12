"""Replay lossless saved pixels and own-state packets through the real source.

This verifies source I/O only. It is not a new closed-loop score and must not
re-use saved physical contacts as outcomes for changed commands/source code.
"""
from pathlib import Path
import argparse,gzip,json,hashlib,os,sys,math

def equivalent(a,b,atol,rtol,path=''):
 if type(a)!=type(b):return [(path,'type')]
 if isinstance(a,dict):
  if a.keys()!=b.keys():return [(path,'keys')]
  return [d for k in a for d in equivalent(a[k],b[k],atol,rtol,path+'.'+k)]
 if isinstance(a,list):
  if len(a)!=len(b):return [(path,'length')]
  return [d for i,(x,y) in enumerate(zip(a,b)) for d in equivalent(x,y,atol,rtol,path+f'[{i}]')]
 if isinstance(a,float):return [] if math.isclose(a,b,abs_tol=atol,rel_tol=rtol) else [(path,'float')]
 return [] if a==b else [(path,'value')]

def main():
 p=argparse.ArgumentParser();p.add_argument('--source-root',type=Path,required=True);p.add_argument('--run',type=Path,required=True);p.add_argument('--spec',type=Path,required=True);p.add_argument('--out',type=Path,required=True);p.add_argument('--atol',type=float,default=0.);p.add_argument('--rtol',type=float,default=0.);a=p.parse_args()
 root=a.source_root.resolve();run=a.run.resolve();out=a.out.resolve()
 if out.exists():raise RuntimeError('Refuse to overwrite replay evidence')
 sys.path[:0]=[str(root),str(root/'vendor')]
 import numpy as np
 from PIL import Image
 from benchmark.runner import resolve_spec
 from benchmark.transport import StrictProcess
 spec,hashes=resolve_spec(a.spec.resolve());out.mkdir(parents=True)
 if spec.get('runtime_mode_contents') is not None:(out/'tracking_mode').write_text(spec['runtime_mode_contents'])
 env=os.environ.copy();env.update(spec.get('environment',{}));env.update(AUTOAIM_CONFIG=spec['autoaim_config'],RMCS_HEADLESS_SHARE=spec['model_share'],ORT_DISABLE_TELEMETRY='1')
 proc=StrictProcess(spec['binary'],spec['executor_yaml'],out,env,timeout=120.)
 total=frames=0;differences=[]
 try:
  proc.reset(dict(episode=0,sim_time_ns=0,own_referee_id=7))
  with gzip.open(run/'actor.jsonl.gz','rt') as f, gzip.open(out/'replayed_outputs.jsonl.gz','wt') as result:
   for raw in f:
    row=json.loads(raw);request=row['request'];frame=request['frame']
    if frame is not None:
     image=run/'input_frames'/f"{frame['frame_id']:06d}.png"
     rgb=np.asarray(Image.open(image).convert('RGB'));bgr=np.ascontiguousarray(rgb[...,::-1])
     assert hashlib.sha256(bgr.tobytes()).hexdigest()==frame['image']['sha256'],'Pixel hash differs'
     # PNG decode is explicitly supported by the frozen headless wrapper.
     frame['image']['path']=str(image);frames+=1
    response=proc.control(request)
    diff=equivalent(row['response'],response,a.atol,a.rtol)
    if diff:differences.append({'control_time_ns':request['control_time_ns'],'fields':diff})
    result.write(json.dumps({'step':row['step'],'response':response},allow_nan=False)+'\n');total+=1
  report={'schema':'saved-pixel-source-replay-v1','source_variant':spec['id'],'input_run':str(run),'ticks':total,'lossless_images_verified':frames,'source_assets':hashes,'atol':a.atol,'rtol':a.rtol,'exact_or_within_declared_float_tolerance':not differences,'different_ticks':len(differences),'differences':differences,'not_a_closed_loop_score':True,'warning':'Changed source may intentionally differ; replay may not substitute saved bullet outcomes for new commands.'}
  (out/'REPLAY_CHECK.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps({k:v for k,v in report.items() if k!='differences'}))
 finally:proc.close()
if __name__=='__main__':main()
