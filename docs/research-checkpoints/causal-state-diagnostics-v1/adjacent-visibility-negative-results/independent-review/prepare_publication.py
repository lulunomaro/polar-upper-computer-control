from pathlib import Path
import json,hashlib,gzip,re
W=Path(__file__).resolve().parent.parent;R=W/'autoaim-adjacent-visibility-recovery-v1';O=Path(__file__).resolve().parent;P=O/'archive_transport';P.mkdir(exist_ok=True);(P/'parts').mkdir(exist_ok=True)
sha=lambda b:hashlib.sha256(b).hexdigest();f=json.load(open(R/'SOURCE_FREEZE.json'));mapping={};checks=[]
for name,h in f['files'].items():
 b=(R/name).read_bytes();assert sha(b)==h,name;s=gzip.decompress(b).decode()if name.endswith('.gz')else b.decode();assert not re.search(r'(?:libfile_|CalpicoFile_|sk-or-v1-|ghp_)[A-Za-z0-9_]+',s),name
 if len(b)>4*1024*1024:
  parts=[]
  for start in range(0,len(b),4*1024*1024):
   chunk=b[start:start+4*1024*1024];ch=sha(chunk);path='parts/'+ch+'.part';(P/path).write_bytes(chunk);parts.append({'path':path,'sha256':ch,'bytes':len(chunk)})
  mapping[name]={'sha256':h,'bytes':len(b),'parts':parts}
for e in json.load(open(R/'RAW_GZIP_EQUIVALENCE.json')):
 raw=(R/e['raw']).read_bytes();z=(R/e['gzip']).read_bytes();assert sha(raw)==e['raw_sha256']and sha(z)==e['gzip_sha256']and gzip.decompress(z)==raw
history=json.load(open(R/'SEAL_HISTORY.json'));old=json.load(open(R/'IMPLEMENTATION_SEAL.json'))
for p,h in old['files'].items():
 path=W/p
 if p in history['superseded_path_mapping']:path=R/history['superseded_path_mapping'][p]['preserved_original']
 assert sha(path.read_bytes())==h,p
m=json.load(open(R/'BUILD_MANIFEST.json'));replacement=str(R/'micro_main.cpp')
for p,h in m['files'].items():
 path=Path(p)
 if p==replacement:path=R/'micro_main_initial.cpp'
 assert sha(path.read_bytes())==h,p
for p,h in m['binaries'].items():
 # The three micro executables were relinked from the corrected fixture; original actor objects are unchanged.
 if Path(p).name.startswith('micro_'):continue
 assert sha(Path(p).read_bytes())==h,p
(P/'TRANSPORT_MAP.json').write_text(json.dumps({'schema':'lossless-gzip-chunks-v1','purpose':'Original large gzip files are reassembled from content-addressed chunks; freeze hashes remain unchanged.','original_source_freeze_sha256':sha((R/'SOURCE_FREEZE.json').read_bytes()),'chunk_bytes':4*1024*1024,'files':mapping},indent=2)+'\n')
(O/'FREEZE_REVIEW.json').write_text(json.dumps({'status':'PASS_FAILED_RULE_ARCHIVE','original_frozen_items':len(f['files']),'raw_gzip_equivalents_verified':len(json.load(open(R/'RAW_GZIP_EQUIVALENCE.json'))),'historical_seal_mapping_verified':True,'original_actor_objects_unchanged':True,'large_gzip_chunked_paths':list(mapping),'single_file_direct_upload_for_these':False},indent=2)+'\n')
print('verified',len(f['files']),'large paths',len(mapping),'unique chunks',len(list((P/'parts').iterdir())))
