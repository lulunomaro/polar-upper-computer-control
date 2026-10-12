from pathlib import Path
import json,subprocess,os
r=Path(__file__).resolve().parent;b=r/'test_build';d=r/'failure_diagnosis';d.mkdir(exist_ok=True)
s=(r/'test/incoming_test.cpp').read_text();s=s.replace('if(l>c.yaw_tolerance||v>c.pitch_tolerance)++accepted_miss;', '''if(l>c.yaw_tolerance||v>c.pitch_tolerance){++accepted_miss;
    std::cerr<<std::setprecision(17)<<"failure "<<d<<' '<<radius<<' '<<omega<<' '<<k<<' '<<geometry<<' '<<velocity<<' '
      <<x->armor_index<<' '<<x->prediction_time<<' '<<x->launch.fly_time<<' '<<x->iterations<<' '
      <<x->launch.yaw<<' '<<x->launch.pitch<<' '<<x->armor.x<<' '<<x->armor.y<<' '<<x->armor.z<<' '
      <<l<<' '<<v<<" hits";
    for(const auto& hit:hits)std::cerr<<' '<<hit.index<<':'<<hit.t<<':'<<hit.lateral<<':'<<hit.vertical;
    std::cerr<<'\\n';
   }''')
src=d/'diagnostic.cpp';src.write_text(s);cmds=json.loads((b/'commands.json').read_text());cc=cmds[1].copy();cc[cc.index('-c')+1]=str(src);cc[cc.index('-o')+1]=str(d/'diagnostic.o');link=cmds[-2].copy();link[link.index(str(b/'test.o'))]=str(d/'diagnostic.o');link[link.index('-o')+1]=str(d/'diagnostic')
for name,cmd in [('compile',cc),('link',link)]:
 with (d/(name+'.log')).open('w') as log:subprocess.run(['nice','-n','10',*cmd],stdout=log,stderr=log,check=True)
with (d/'result.log').open('w') as log:
 p=subprocess.run(['nice','-n','10',str(d/'diagnostic'),str(d/'baseline_snapshots.tsv')],stdout=log,stderr=log,env={**os.environ,'ASAN_OPTIONS':'detect_leaks=0','UBSAN_OPTIONS':'halt_on_error=1'})
print('exit',p.returncode)
