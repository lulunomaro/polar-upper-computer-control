import sys,unittest,tempfile,json,gzip,hashlib,copy,zipfile
from pathlib import Path
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]));import portable_replay as p
H=lambda b:hashlib.sha256(b).hexdigest()
class TestPortable(unittest.TestCase):
 def setUp(self):
  self.tmp=tempfile.TemporaryDirectory();self.root=Path(self.tmp.name);self.w=self.root/'workspace';self.r=self.root/'runtime';self.w.mkdir();self.r.mkdir();self.m={'schema':'rmcs-fixed-input-relocation-v1','profiles':{'t2':{'actor_asset':'t2'},'t3b':{'actor_asset':'t3b'}},'model_asset':'model','executor_asset':'executor','config_asset':'config','loader_asset':'loader','assets':[],'cases':[],'native_response_fields':[],'archives':[]}
  def add(id,ref,data,profiles=['t2','t3b']):
   file=p.resolve_reference(ref,self.w,self.r);file.parent.mkdir(parents=True,exist_ok=True);file.write_bytes(data);self.m['assets'].append({'id':id,'path':ref,'sha256':H(data),'bytes':len(data),'profiles':profiles,'role':'test'});return id
  self.add=add
  add('t2','@RUNTIME@/actors/t2',b'T2',['t2']);add('t3b','@RUNTIME@/actors/t3b',b'T3B',['t3b']);add('model','@RUNTIME@/models/shenzhen-0526.onnx',b'MODEL');add('executor','@RUNTIME@/configs/executor.yaml',b'config: value\n');add('config','@RUNTIME@/configs/candidate.yaml',b'detector:\n  model_location: ../models/shenzhen-0526.onnx\n');add('loader','@RUNTIME@/lib/loader',b'LOADER')
  for i in range(3):
   frames={f'{j:06}.png':'png'+str(i) for j in range(901)};rows=[{'time_s':j*.01,'request':{'control_time_ns':j*10000000,'frame':{'frame_id':j,'image':{'path':'OLD_UNUSABLE'}} if j<901 else None}} for j in range(2501)];data=gzip.compress(('\n'.join(json.dumps(x) for x in rows)+'\n').encode());add('requests'+str(i),f'case{i}/actor.jsonl.gz',data);add('png'+str(i),f'case{i}/image.png',b'IMAGE'+bytes([i]));self.m['cases'].append({'name':'case'+str(i),'actor_asset':'requests'+str(i),'frame_assets':frames,'ticks':2501})
 def tearDown(self):self.tmp.cleanup()
 def asset(self,id):return next(x for x in self.m['assets'] if x['id']==id)
 def reject(self,fn,needle):
  with self.assertRaisesRegex(p.ReproductionError,needle):fn()
 def test_both_profiles(self):
  for role in ['t2','t3b']:
   paths,r=p.verify(self.m,self.w,self.r,role);self.assertEqual(len(r['cases']),3);self.assertFalse(r['actor_executed']);self.assertNotIn('t2' if role=='t3b' else 't3b',paths)
 def test_relative_roots(self):
  self.assertEqual(p.resolve_reference('a',self.w,self.r),self.w/'a');self.assertEqual(p.resolve_reference('@WORKSPACE@/a',self.w,self.r),self.w/'a');self.assertEqual(p.resolve_reference('@RUNTIME@/a',self.w,self.r),self.r/'a')
 def test_absolute_rejected(self):self.reject(lambda:p.resolve_reference('/etc/passwd',self.w,self.r),'refused')
 def test_traversal_rejected(self):self.reject(lambda:p.resolve_reference('@RUNTIME@/../outside',self.w,self.r),'refused')
 def test_unknown_token_rejected(self):self.reject(lambda:p.resolve_reference('@PYTHON_RUNTIME@/lib',self.w,self.r),'Unknown')
 def test_legacy_unexpanded_token_rejected(self):self.reject(lambda:p.resolve_reference('@WORKSPACE/path',self.w,self.r),'Unknown')
 def test_backslash_rejected(self):self.reject(lambda:p.resolve_reference('a\\b',self.w,self.r),'Invalid path')
 def test_symlink_escape(self):
  (self.w/'escape').symlink_to(self.root/'outside');self.reject(lambda:p.resolve_reference('escape/x',self.w,self.r),'escapes')
 def test_duplicate_asset_id(self):self.m['assets'].append(copy.deepcopy(self.m['assets'][0]));self.reject(lambda:p.validate_manifest(self.m),'duplicate asset id')
 def test_duplicate_path(self):self.asset('t3b')['path']=self.asset('t2')['path'];self.reject(lambda:p.validate_manifest(self.m),'duplicate logical')
 def test_invalid_hash(self):self.asset('model')['sha256']='wrong';self.reject(lambda:p.validate_manifest(self.m),'SHA256')
 def test_missing_file(self):
  (self.r/'models/shenzhen-0526.onnx').unlink();self.reject(lambda:p.verify(self.m,self.w,self.r,'t3b'),'MISSING_FILE')
 def test_same_length_wrong_bytes(self):
  (self.r/'models/shenzhen-0526.onnx').write_bytes(b'WRONG');self.reject(lambda:p.verify(self.m,self.w,self.r,'t3b'),'SHA256_MISMATCH')
 def test_wrong_size(self):(self.r/'models/shenzhen-0526.onnx').write_bytes(b'X');self.reject(lambda:p.verify(self.m,self.w,self.r,'t3b'),'SIZE_MISMATCH')
 def test_missing_profile_asset(self):self.asset('model')['profiles']=['t2'];self.reject(lambda:p.verify(self.m,self.w,self.r,'t3b'),'omitted')
 def test_nonfinite_json(self):self.reject(lambda:p.strict_loads('{"x":NaN}'),'Nonfinite')
 def test_original_request_is_not_mutated(self):
  paths,_=p.verify(self.m,self.w,self.r,'t3b');original={'time_s':.01,'request':{'control_time_ns':10000000,'frame':{'frame_id':0,'image':{'path':'old'}}}};before=copy.deepcopy(original);q=p.make_request(original,self.m['cases'][0],paths);self.assertEqual(before,original);self.assertEqual(q['time_s'],.01);self.assertEqual(q['frame']['image']['path'],str(self.w/'case0/image.png'))
 def test_numeric_injection_rejected(self):self.reject(lambda:p.make_request({'time_s':0,'request':{'observation_replay':{}}},None,None),'Numeric')
 def test_cli_dry_run_never_spawns(self):
  manifest=self.root/'manifest.json';manifest.write_text(json.dumps(self.m));out=self.root/'new_output'
  with patch.object(p.subprocess,'Popen',side_effect=AssertionError('MUST NOT EXECUTE')):code=p.main(['--manifest',str(manifest),'--workspace-root',str(self.w),'--runtime-root',str(self.r),'--output',str(out),'--dry-run'])
  self.assertEqual(code,0);self.assertTrue((out/'verification.json').is_file());self.assertFalse((out/'replay_result.json').exists())
 def test_existing_output_refused(self):
  out=self.root/'existing';out.mkdir();(out/'keep').write_text('original')
  with self.assertRaises(SystemExit):p.main(['--workspace-root',str(self.w),'--runtime-root',str(self.r),'--output',str(out),'--dry-run'])
  self.assertEqual((out/'keep').read_text(),'original')
 def make_archive(self):
  a=self.asset('t3b');a.update(source_archive='input.zip',source_member='native/actor');root=self.root/'archives';root.mkdir();z=root/'input.zip'
  with zipfile.ZipFile(z,'w') as f:f.writestr('native/actor',b'T3B')
  self.m['archives']=[{'filename':z.name,'sha256':p.sha256(z),'bytes':z.stat().st_size}];(self.r/'actors/t3b').unlink();return root
 def test_archive_whitelist_import(self):
  root=self.make_archive();result=p.prepare_input_archives(self.m,root,self.w,self.r,'t3b');self.assertEqual(result['imported_files'],1);self.assertEqual((self.r/'actors/t3b').read_bytes(),b'T3B')
 def test_wrong_archive_rejected_before_write(self):
  root=self.make_archive();self.m['archives'][0]['sha256']='0'*64;self.reject(lambda:p.prepare_input_archives(self.m,root,self.w,self.r,'t3b'),'hash/size');self.assertFalse((self.r/'actors/t3b').exists())
 def test_existing_wrong_input_never_overwritten(self):
  root=self.make_archive();(self.r/'actors/t3b').write_bytes(b'BAD');self.reject(lambda:p.prepare_input_archives(self.m,root,self.w,self.r,'t3b'),'refusing overwrite');self.assertEqual((self.r/'actors/t3b').read_bytes(),b'BAD')
 def test_mismatched_member_rejected(self):
  root=self.make_archive();self.asset('t3b')['source_member']='missing';self.reject(lambda:p.prepare_input_archives(self.m,root,self.w,self.r,'t3b'),'member')
 def split_manifest(self):
  part=self.root/'piece.json';part.write_text(json.dumps({'assets':self.m['assets'],'cases':self.m['cases']}));top={**self.m,'assets':[],'cases':[],'parts':[{'path':'piece.json','bytes':part.stat().st_size,'sha256':p.sha256(part)}]};main=self.root/'main.json';main.write_text(json.dumps(top));return main,part,top
 def test_fragment_relative_to_manifest_not_cwd(self):
  main,part,top=self.split_manifest();loaded=p.load_manifest(main);self.assertEqual(loaded['assets'],self.m['assets']);p.verify(loaded,self.w,self.r,'t3b')
 def test_fragment_wrong_hash(self):
  main,part,top=self.split_manifest();top['parts'][0]['sha256']='0'*64;main.write_text(json.dumps(top));self.reject(lambda:p.load_manifest(main),'fragment hash')
 def test_fragment_missing(self):
  main,part,top=self.split_manifest();part.unlink();self.reject(lambda:p.load_manifest(main),'Missing manifest fragment')
 def test_fragment_traversal(self):
  main,part,top=self.split_manifest();top['parts'][0]['path']='../piece.json';main.write_text(json.dumps(top));self.reject(lambda:p.load_manifest(main),'refused')
 def test_fragment_symlink_escape(self):
  main,part,top=self.split_manifest();outside=self.root.parent/(self.root.name+'outside');outside.write_text('{}')
  try:
   part.unlink();part.symlink_to(outside);self.reject(lambda:p.load_manifest(main),'escapes')
  finally:outside.unlink()
 def test_fragment_invalid_descriptor(self):
  main,part,top=self.split_manifest();top['parts'][0]['bytes']=True;main.write_text(json.dumps(top));self.reject(lambda:p.load_manifest(main),'identity')
if __name__=='__main__':unittest.main()
