from pathlib import Path
import json,hashlib,subprocess,time,struct,re
R=Path(__file__).resolve().parent;W=R.parent;OLD=W/'autoaim-adjacent-visibility-recovery-v1';sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
c=json.loads((R/'CONFIG_IDENTITY.json').read_text());config=W/c['configuration_path'];assert sha(config)==c['configuration_sha256'];b=config.read_text().split('detector:\n')[1].split('\ntracker:\n')[0];score=float(re.search(r'^  score_threshold: (.+)$',b,re.M)[1]);assert score==c['actually_parsed_NMS_score_threshold'];floor=struct.unpack('f',struct.pack('f',score))[0];assert floor.hex()in(R/'source/module/tracker/frozen_observation_config.hpp').read_text()
assert json.loads((R/'HELPER_RUN.json').read_text())['exit']==0
for p,h in json.loads((R/'IMPLEMENTATION_SEAL.json').read_text())['files'].items():assert sha(R/p)==h,p
m=json.loads((OLD/'BUILD_MANIFEST.json').read_text());binary_dir=R/'bin';binary_dir.mkdir(exist_ok=True);commands=json.loads((R/'BUILD_PROGRESS.json').read_text());files={str(config):sha(config)}
for p in(R/'source').rglob('*'):
 if p.is_file():files[str(p)]=sha(p)
(R/'PRECOMPILE_RESUME_SEAL.json').open('x').write(json.dumps({'files':files,'helper_seal':sha(R/'HELPER_SOURCE_SEAL.json'),'implementation_seal':sha(R/'IMPLEMENTATION_SEAL.json'),'script':sha(Path(__file__))},indent=2)+'\n')
def call(name,cmd):
 t=time.monotonic()
 with(R/(name+'_resume.log')).open('x')as f:p=subprocess.run(['nice','-n','10',*cmd],stdout=f,stderr=f)
 commands.append({'name':name,'command':cmd,'exit':p.returncode,'elapsed_s':time.monotonic()-t});(R/'BUILD_RESUME_PROGRESS.json').write_text(json.dumps(commands,indent=2)+'\n')
 if p.returncode:raise RuntimeError(name)
for name in ['candidate','isolation']:
 compile=next(x['command']for x in m['commands']if x['name']==name+'_compile');compile=[x.replace(str(OLD/'source'),str(R/'source')) for x in compile];compile[compile.index('-o')+1]=str(R/(name+'.o'));
 if name=='candidate':
  assert sha(R/'candidate.o')==json.loads((R/'LINK_FAILURE_NOTE.json').read_text())['retained_candidate_object_sha256']
 else:call(name+'_compile',compile)
 link=next(x['command']for x in m['commands']if x['name']==name+'_native_link');link=[str(R/(name+'.o'))if x==str(OLD/(name+'.o'))else x for x in link];link[link.index('-o')+1]=str(binary_dir/name);call(name+'_native_link',link)
 for x in link:
  p=Path(x)
  if p.is_file()and(p.suffix=='.o'or'.so'in p.name):files[str(p)]=sha(p)
 for fixture in ['micro','motion','recorded','lifecycle']:
  link=next(x['command']for x in m['commands']if x['name']==fixture+'_'+name+'_link');link=[str(R/(name+'.o'))if x==str(OLD/(name+'.o'))else str(OLD/'micro_main_rev02.o')if x==str(OLD/'micro_main.o')else x for x in link];link[link.index('-o')+1]=str(binary_dir/(fixture+'_'+name));call(fixture+'_'+name+'_link',link)
  for x in link:
   p=Path(x)
   if p.is_file()and(p.suffix=='.o'or'.so'in p.name):files[str(p)]=sha(p)
# Pre-existing actual T2 baseline and fixture outputs are reused only with explicit hash identities.
for p in[OLD/'baseline.o',OLD/'bin/baseline',OLD/'BUILD_MANIFEST.json',OLD/'MICRO_FIXTURE_REV02.json']:
 files[str(p)]=sha(p)
(R/'BUILD_MANIFEST.json').open('x').write(json.dumps({'scope':'Two new native model TUs only, all other objects reused; original T2 full-state baseline reused, no failed70 model as baseline','commands':commands,'files':files,'binaries':{str(p):sha(p)for p in binary_dir.iterdir()},'actual_config_score_threshold':score,'float32_floor':floor},indent=2)+'\n')
