from pathlib import Path
import unittest,tempfile,subprocess,sys,json,hashlib
SCRIPT=Path(__file__).with_name('verify_inventory.py')
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
class Boundaries(unittest.TestCase):
 def test_existing_destination_is_never_written(self):
  with tempfile.TemporaryDirectory()as td:
   p=Path(td);(p/'sentinel').write_text('keep');before={x.name:x.read_bytes()for x in p.iterdir()}
   r=subprocess.run([sys.executable,str(SCRIPT),'--workspace',td,'--out',td],capture_output=True)
   self.assertNotEqual(r.returncode,0);self.assertEqual(before,{x.name:x.read_bytes()for x in p.iterdir()})
 def test_identity_mismatch_returns_nonzero_and_preserves_failure(self):
  with tempfile.TemporaryDirectory()as td:
   w=Path(td);h=w/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild';h.mkdir(parents=True)
   def put(p,b):p.parent.mkdir(parents=True,exist_ok=True);p.write_bytes(b);return p
   def dump(p,x):put(p,json.dumps(x).encode())
   files={}
   for n in ['upstream','candidate']:
    p=put(h/n/'one.cpp',b'unchanged')
    files[n+'_files']=[{'path':'one.cpp','sha256':('0'*64 if n=='upstream'else sha(p))}]
    s={};hh={}
    for k in ['binary','executor_yaml','autoaim_config']:
     p=put(h/'configs'/f'{n}_{k}',b'fixture\n');s[k]=p.name;hh[k]=sha(p)
    model=put(h/'models/shenzhen-0526.onnx',b'not an executable model')
    s.update(sha256=hh,model_share='../models',model_sha256=sha(model));dump(h/'configs'/f'{n}_spec.json',s)
    put(h/'configs'/f'{n}.yaml',b'fixture\n')
   dump(h/'SOURCE_MANIFEST.json',dict(files,upstream_commit='synthetic'))
   binary=put(w/'t2',b'not executable');dump(w/'autoaim-t2-stage1-regression/actor_qualification/FORMAL_BUILD_MANIFEST.json',{'variants':[{'name':'test','link':['-o',str(binary)],'binary_sha256':sha(binary)}]})
   stream=put(w/'stream.jsonl',b'{"observation_replay": {}}\n');dump(w/'autoaim-angular-continuous-q-candidate-v1/INPUTS.json',{'streams':[{'name':'test','requests':str(stream),'source_run':str(w/'source'),'kind':'synthetic'}]})
   out=w/'new';r=subprocess.run([sys.executable,str(SCRIPT),'--workspace',str(w),'--out',str(out)],capture_output=True)
   self.assertEqual(r.returncode,1,r.stderr.decode());self.assertFalse(json.loads((out/'INVENTORY.json').read_text())['all_pass'])
if __name__=='__main__':unittest.main()
