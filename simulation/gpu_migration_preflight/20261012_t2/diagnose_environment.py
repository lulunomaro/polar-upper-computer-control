"""User-run, credential-free local capability probe. No network or installation."""
from pathlib import Path
import argparse,datetime,hashlib,importlib.metadata,json,os,platform,shutil,subprocess,sys
VERSIONS=('mujoco','numpy','Pillow','opencv-python','opencv-python-headless','PyOpenGL','onnxruntime','onnxruntime-gpu','openvino')
T2_BINARY='e69fbb9eb39bb421458ada703656d7d83446fe0f749fa5bdf28ac612d397e795'
MODEL='b53470b42a5778aca8f3382ebe3c623482599cbf8ebad2e9a0dcc0c7f42c9255'
def digest(p):
 h=hashlib.sha256()
 with Path(p).open('rb') as f:
  for b in iter(lambda:f.read(1048576),b''):h.update(b)
 return h.hexdigest()
def command(args,timeout=20):
 try:
  r=subprocess.run(args,capture_output=True,text=True,timeout=timeout,check=False)
  return {'returncode':r.returncode,'stdout':r.stdout.strip(),'stderr':r.stderr.strip()}
 except (OSError,subprocess.TimeoutExpired) as e:return {'error':type(e).__name__+': '+str(e)}
def probe_modules():
 result={}
 for name in VERSIONS:
  try:result[name]=importlib.metadata.version(name)
  except importlib.metadata.PackageNotFoundError:result[name]=None
 return result
EGL_CODE='''import hashlib,json
import mujoco
from OpenGL.GL import glGetString,GL_VENDOR,GL_RENDERER,GL_VERSION
m=mujoco.MjModel.from_xml_string('<mujoco><visual><global offwidth="320" offheight="240"/></visual><worldbody><light pos="0 0 3"/><geom type="plane" size="2 2 .1"/><geom type="sphere" pos="0 0 .2" size=".15" rgba="1 0 0 1"/></worldbody></mujoco>')
d=mujoco.MjData(m);mujoco.mj_forward(m,d)
r=mujoco.Renderer(m,240,320)
try:
 r.update_scene(d);p=r.render();print(json.dumps({'shape':list(p.shape),'dtype':str(p.dtype),'rgb_sha256':hashlib.sha256(p.tobytes()).hexdigest(),'gl':{n:(glGetString(v) or b'').decode(errors='replace') for n,v in [('vendor',GL_VENDOR),('renderer',GL_RENDERER),('version',GL_VERSION)]}}))
finally:r.close()
'''
def run_probe(args):
 result={'schema':'gpu-migration-capability-probe-v1','probe_script_sha256':digest(__file__),'utc':datetime.datetime.now(datetime.timezone.utc).isoformat(),'scope':'Capability only. Not benchmark qualification, equivalence, speed or score. No SSH/network/install performed.','python':sys.version,'machine':platform.machine(),'system':platform.system(),'packages':probe_modules(),'original_actor_backend':'OpenVINO C++ infer_device CPU, unchanged in renderer-only migration','remote_equivalence_established':False}
 exe=shutil.which('nvidia-smi');result['nvidia_smi']=command([exe,'--query-gpu=name,driver_version,memory.total','--format=csv,noheader']) if exe else {'error':'nvidia-smi not on PATH'}
 result['onnxruntime']=command([sys.executable,'-c','import json,onnxruntime as o;print(json.dumps({"version":o.__version__,"available_providers":o.get_available_providers()}))'])
 result['openvino_python_optional']=command([sys.executable,'-c','import json,openvino as o;print(json.dumps({"version":o.__version__,"available_devices":o.Core().available_devices}))'])
 for label,path,expected in [('actor',args.actor_binary,T2_BINARY),('model',args.model,MODEL)]:
  if path:
   try:
    actual=digest(path);result[label]={'filename':path.name,'sha256':actual,'matches_frozen':actual==expected}
    if label=='actor' and actual==expected:result['trusted_actor_shared_libraries']=command(['ldd',str(path.resolve())])
   except OSError as e:result[label]={'filename':path.name,'matches_frozen':False,'error':type(e).__name__+': '+str(e)}
 if args.egl_smoke:
  env=dict(os.environ);env['MUJOCO_GL']='egl';env['EGL_PLATFORM']='surfaceless'
  try:
   p=subprocess.run([sys.executable,'-c',EGL_CODE],env=env,text=True,capture_output=True,timeout=30)
   result['egl_smoke']={'returncode':p.returncode,'stdout':p.stdout.strip(),'stderr':p.stderr.strip()}
   if p.returncode==0:
    data=json.loads(p.stdout);result['egl_smoke']['data']=data;result['nvidia_gl_reported']='nvidia' in (data['gl']['vendor']+' '+data['gl']['renderer']).lower()
  except (OSError,subprocess.TimeoutExpired,ValueError) as e:result['egl_smoke']={'error':type(e).__name__+': '+str(e)}
 else:result['egl_smoke']={'status':'not_requested'}
 return result
if __name__=='__main__':
 a=argparse.ArgumentParser();a.add_argument('--output',type=Path,required=True);a.add_argument('--actor-binary',type=Path);a.add_argument('--model',type=Path);a.add_argument('--egl-smoke',action='store_true');args=a.parse_args()
 if args.output.exists():raise SystemExit('Preserve existing diagnostic output; choose a new name.')
 result=run_probe(args);args.output.write_text(json.dumps(result,indent=2,allow_nan=False)+'\n');print(args.output)
