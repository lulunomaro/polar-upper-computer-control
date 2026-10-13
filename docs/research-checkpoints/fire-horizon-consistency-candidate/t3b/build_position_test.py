from pathlib import Path
import json,subprocess,os
r=Path(__file__).resolve().parent;b=r/'test_build';cmds=json.loads((b/'commands.json').read_text());cc=cmds[1].copy();cc[cc.index('-c')+1]=str(r/'test/position_test.cpp');cc[cc.index('-o')+1]=str(b/'position_test.o');link=cmds[-2].copy();link[link.index(str(b/'test.o'))]=str(b/'position_test.o');link[link.index('-o')+1]=str(b/'position_test')
for name,cmd in [('compile',cc),('link',link)]:
 with (b/('position_'+name+'.log')).open('w') as log:subprocess.run(['nice','-n','10',*cmd],stdout=log,stderr=log,check=True)
with (b/'position_result.log').open('w') as log:
 subprocess.run([str(b/'position_test')],stdout=log,stderr=log,check=True,env={**os.environ,'ASAN_OPTIONS':'detect_leaks=0','UBSAN_OPTIONS':'halt_on_error=1'})
