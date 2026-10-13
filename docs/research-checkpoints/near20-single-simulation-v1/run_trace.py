from pathlib import Path
import os,json,subprocess,re,hashlib
R=Path(__file__).resolve().parent;B=R.parent/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild';libs=B/'deps';env=dict(os.environ,AUTOAIM_CONFIG=str(R/'config.yaml'),RMCS_HEADLESS_SHARE=str(B/'candidate'),ORT_DISABLE_TELEMETRY='1');env['LD_LIBRARY_PATH']=':'.join(str(libs/x)for x in['usr/lib/x86_64-linux-gnu','openvino_cpp/runtime/lib/intel64','openvino_cpp/runtime/3rdparty/tbb/lib']);out=[]
for name in ['center20','center30','center50']:
 with(R/'frames'/f'{name}.request.jsonl').open()as fi,(R/'frames'/f'{name}.trace.response.jsonl').open('x')as fo,(R/'frames'/f'{name}.trace.stderr.log').open('x')as fe:p=subprocess.run([str(R/'native_single_trace'),str(R/'executor.yaml')],stdin=fi,stdout=fo,stderr=fe,cwd=R,env=env)
 same=(R/'frames'/f'{name}.response.jsonl').read_bytes()==(R/'frames'/f'{name}.trace.response.jsonl').read_bytes();line=next(x for x in(R/'frames'/f'{name}.trace.stderr.log').read_text().splitlines()if x.startswith('[NEAR20_DETECTOR]'));print(name,same,line)
 out.append(dict(name=name,exit=p.returncode,stdout_byte_exact_original=same,trace=line));assert same and p.returncode==0
(R/'DETECTOR_TRACE_RESULT.json').open('x').write(json.dumps(out,indent=2))
