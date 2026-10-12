from pathlib import Path
import json,hashlib,gzip,re,shutil,tempfile,subprocess
W=Path(__file__).resolve().parent.parent;O=Path(__file__).resolve().parent;R=W/'autoaim-observation-conditioned-numeric-v1';T=O/'numeric_archive_transport';T.mkdir(exist_ok=True);f=json.load(open(R/'SOURCE_FREEZE.json'));sha=lambda b:hashlib.sha256(b).hexdigest();mapping={}
for n,h in f['files'].items():
 b=(R/n).read_bytes();assert sha(b)==h,n;s=gzip.decompress(b).decode()if n.endswith('.gz')else b.decode();assert not re.search(r'(?:libfile_|CalpicoFile_|sk-or-v1-|ghp_)[A-Za-z0-9_]+',s),n
 if len(b)>4*1024*1024:
  parts=[]
  for off in range(0,len(b),4*1024*1024):
   p=b[off:off+4*1024*1024];name='parts/'+sha(p)+'.part';dst=T/name;dst.parent.mkdir(exist_ok=True);dst.write_bytes(p);parts.append({'path':name,'sha256':sha(p),'bytes':len(p)})
  mapping[n]={'sha256':h,'bytes':len(b),'parts':parts}
 else:
  dst=T/n;dst.parent.mkdir(parents=True,exist_ok=True);dst.write_bytes(b)
shutil.copy2(R/'SOURCE_FREEZE.json',T/'SOURCE_FREEZE.json');shutil.copy2(W/'autoaim-adjacent-visibility-independent-review-v1/archive_transport/reassemble.py',T/'reassemble.py')
(T/'TRANSPORT_MAP.json').write_text(json.dumps({'schema':'lossless-gzip-chunks-v1','original_source_freeze_sha256':sha((R/'SOURCE_FREEZE.json').read_bytes()),'chunk_bytes':4*1024*1024,'files':mapping},indent=2)+'\n')
(T/'TRANSPORT_README.md').write_text('This is a rejected numerical candidate, not production qualification. Large frozen text/gzip files are stored as lossless content-addressed chunks. Run python reassemble.py NEW_EMPTY_DIRECTORY to recover all135 original frozen files. RAW_GZIP_EQUIVALENCE maps55 logical JSONL logs to37 unique gzip payloads. Existing T2/T3B baseline data is referenced at its frozen identity. No detector/render rerun is claimed.\n')
new=tempfile.mkdtemp(prefix='observation-prereq-reassembly-');r=subprocess.run(['python',str(T/'reassemble.py'),new],capture_output=True,text=True,check=True);report=json.loads(r.stdout);assert all(sha((Path(new)/n).read_bytes())==h for n,h in f['files'].items());report['independent_fresh_directory_hash_comparison']=True;(O/'NUMERIC_REASSEMBLY_REVIEW.json').write_text(json.dumps(report,indent=2)+'\n')
idx=[];prefix='docs/research-checkpoints/causal-state-diagnostics-v1/observation-conditioned-numeric-negative'
for p in sorted(T.rglob('*')):
 if not p.is_file():continue
 b=p.read_bytes();idx.append({'source':str(p.relative_to(W)),'path':prefix+'/'+str(p.relative_to(T)),'sha':hashlib.sha1(b'blob '+str(len(b)).encode()+b'\0'+b).hexdigest(),'bytes':len(b),'encoding':'base64'if p.suffix in ['.gz','.part']else'utf-8'})
for n in ['verify_numeric_isolation.py','ALL_ISOLATION_REVIEW.json','MECHANISM_REVIEW.json','verify_final_results.py','RESULT_REVIEW.json','NUMERIC_REASSEMBLY_REVIEW.json','prepare_numeric_archive.py']:
 p=O/n;b=p.read_bytes();idx.append({'source':str(p.relative_to(W)),'path':prefix+'/independent-review/'+n,'sha':hashlib.sha1(b'blob '+str(len(b)).encode()+b'\0'+b).hexdigest(),'bytes':len(b),'encoding':'utf-8'})
(O/'numeric_publish_index.json').write_text(json.dumps(idx));print(json.dumps({'files':len(idx),'unique_chunks':len(list((T/'parts').iterdir())),'reassembly':report}))
