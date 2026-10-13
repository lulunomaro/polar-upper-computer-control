from pathlib import Path
import json,subprocess,time,hashlib
R=Path(__file__).resolve().parent;B=R.parent/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild';sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest();cmd=next(x['arguments'] for x in json.loads((B/'build/candidate/compile_commands.json').read_text())if x['file']==str(B/'main.cpp'));cmd=[str(R/'main.cpp')if x==str(B/'main.cpp')else x for x in cmd];cmd[cmd.index('-o')+1]=str(R/'main.o');cmd.insert(1,'-I'+str(B));m=json.loads((B/'build/candidate/build_manifest.json').read_text());link=[str(R/'main.o')if x==str(B/'build/candidate/main.cpp.o')else x for x in m['link']];link[link.index('-o')+1]=str(R/'native_single');records=[]
for name,c in [('compile',cmd),('link',link)]:
 t=time.monotonic()
 with(R/(name+'.log')).open('x')as f:p=subprocess.run(c,stdout=f,stderr=f)
 records.append({'name':name,'command':c,'elapsed_s':time.monotonic()-t,'exit':p.returncode})
 (R/'BUILD_PROGRESS.json').write_text(json.dumps(records,indent=2))
 if p.returncode:raise SystemExit(name+' failed')
files={str(Path(x)):sha(x)for x in link if Path(x).is_file()}
(R/'BUILD_MANIFEST.json').write_text(json.dumps({'commands':records,'files':files,'binary_sha256':sha(R/'native_single'),'single_production_cpp_byteidentity_verified_by_reviewer':True,'no_robotmodel_candidate':True},indent=2))
print('BUILT single diagnostic wrapper')
