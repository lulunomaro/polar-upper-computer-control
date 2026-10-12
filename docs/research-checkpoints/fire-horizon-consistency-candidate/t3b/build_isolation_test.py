from pathlib import Path
import json,subprocess,os
r=Path(__file__).resolve().parent;b=r/'test_build';commands=json.loads((b/'commands.json').read_text());cc=commands[3].copy();cc[1:1]=['-DRMCS_T3A_TRACE','-DRMCS_T3A_PRESERVE_ORIGINAL'];cc[cc.index('-o')+1]=str(b/'isolation.o');link=commands[-1].copy();link[link.index(str(b/'candidate.o'))]=str(b/'isolation.o');link[link.index('-o')+1]=str(b/'isolation')
for name,cmd in [('compile',cc),('link',link)]:
 with (b/('isolation_'+name+'.log')).open('w') as log:subprocess.run(['nice','-n','10',*cmd],stdout=log,stderr=log,check=True)
(b/'isolation_commands.json').write_text(json.dumps([cc,link],indent=2)+'\n')
with (b/'isolation_result.log').open('w') as out,(b/'isolation_events.jsonl').open('w') as err:
 subprocess.run(['nice','-n','10',str(b/'isolation'),str(b/'isolation_snapshots.tsv')],stdout=out,stderr=err,check=True,env={**os.environ,'ASAN_OPTIONS':'detect_leaks=0','UBSAN_OPTIONS':'halt_on_error=1'})
