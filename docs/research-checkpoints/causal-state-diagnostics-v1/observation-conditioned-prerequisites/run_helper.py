from pathlib import Path
import json,hashlib,subprocess,time,re,struct
R=Path(__file__).resolve().parent;W=R.parent;sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
c=json.loads((R/'CONFIG_IDENTITY.json').read_text());config=W/c['configuration_path'];assert sha(config)==c['configuration_sha256'];s=config.read_text();b=s[s.index('detector:\n'):s.index('\ntracker:\n')];score=float(re.search(r'^  score_threshold: (.+)$',b,re.M)[1]);floor=struct.unpack('f',struct.pack('f',score))[0];assert score==c['actually_parsed_NMS_score_threshold']and floor==c['detector_float32_score_threshold_as_double'];assert floor.hex()in(R/'source/module/tracker/frozen_observation_config.hpp').read_text()
paths=[R/'test_visibility.cpp',R/'source/module/tracker/observation_visibility.hpp',R/'source/module/tracker/frozen_observation_config.hpp',Path(__file__),R/'PROPOSAL_SEAL_REV02.json',R/'CONFIG_IDENTITY.json'];(R/'HELPER_SOURCE_SEAL.json').open('x').write(json.dumps({'status':'Before helper compilation or test outputs','files':{str(p):sha(p)for p in paths}},indent=2)+'\n')
cmd=['/usr/bin/g++','-std=c++23','-O2','-Wall','-Wextra','-Werror','-pedantic','-I'+str(R/'source'),str(R/'test_visibility.cpp'),'-o',str(R/'test_visibility')];t=time.monotonic()
with(R/'HELPER_COMPILE.log').open('x')as f:subprocess.run(cmd,stdout=f,stderr=f,check=True)
elapsed=time.monotonic()-t
with(R/'HELPER_RESULT.log').open('x')as f:p=subprocess.run([str(R/'test_visibility')],stdout=f,stderr=f)
(R/'HELPER_RUN.json').open('x').write(json.dumps({'compile':cmd,'compile_elapsed_s':elapsed,'binary_sha256':sha(R/'test_visibility'),'exit':p.returncode,'output_sha256':sha(R/'HELPER_RESULT.log'),'read_config_sha256':sha(config),'read_threshold_decimal':score,'read_float32_threshold':floor},indent=2)+'\n');print((R/'HELPER_RESULT.log').read_text())
if p.returncode:raise SystemExit(p.returncode)
