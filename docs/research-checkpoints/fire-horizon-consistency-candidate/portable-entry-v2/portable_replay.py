#!/usr/bin/env python3
"""Offline relocation verifier and opt-in fixed-image replay. No downloads/builds/rendering."""
from __future__ import annotations
import argparse, copy, gzip, hashlib, json, math, os, re, selectors, subprocess, sys, time, zipfile, tempfile
from pathlib import Path

class ReproductionError(Exception): pass

def fail(message): raise ReproductionError(message)
def sha256(path):
    h=hashlib.sha256()
    with Path(path).open('rb') as f:
        for b in iter(lambda:f.read(1024*1024),b''): h.update(b)
    return h.hexdigest()
def strict_loads(text):
    def bad(value): fail('Nonfinite JSON value: '+value)
    return json.loads(text,parse_constant=bad)
def load_json(path):
    try:return strict_loads(Path(path).read_text(encoding='utf-8'))
    except (OSError,ValueError) as e:fail(f'Cannot read JSON {path}: {e}')
def canonical(value):return json.dumps(value,sort_keys=True,separators=(',',':'),ensure_ascii=False,allow_nan=False)+'\n'

def resolve_reference(reference,workspace_root,runtime_root):
    """Only relative logical roots; old machine-absolute paths are intentionally refused."""
    if not isinstance(reference,str) or not reference or '\\' in reference:fail('Invalid path reference: '+repr(reference))
    if reference.startswith('@WORKSPACE@/'):
        root=Path(workspace_root);relative=reference[len('@WORKSPACE@/'):]
    elif reference.startswith('@RUNTIME@/'):
        root=Path(runtime_root);relative=reference[len('@RUNTIME@/'):]
    elif reference.startswith('@'):
        fail('Unknown/unexpanded logical root: '+reference)
    else:root=Path(workspace_root);relative=reference
    p=Path(relative)
    if p.is_absolute() or '..' in p.parts or not p.parts:fail('Absolute/traversing manifest path refused: '+reference)
    root=root.resolve();resolved=(root/p).resolve()
    if not resolved.is_relative_to(root):fail('Path/symlink escapes selected root: '+reference)
    return resolved

def load_manifest(path):
    manifest=load_json(path)
    if not isinstance(manifest,dict):fail('Manifest must be an object')
    if not isinstance(manifest.get('parts',[]),list):fail('Manifest parts must be a list')
    for part in manifest.get('parts',[]):
        if not isinstance(part,dict) or set(part)!={'path','bytes','sha256'}:fail('Invalid manifest fragment descriptor')
        if type(part['bytes'])is not int or part['bytes']<0 or not re.fullmatch(r'[0-9a-f]{64}',str(part['sha256'])):fail('Invalid manifest fragment identity')
        ref=part['path']
        if not isinstance(ref,str) or ref.startswith('@'):fail('Fragment must be relative to the main manifest')
        source=resolve_reference(ref,Path(path).parent,Path(path).parent)
        if not source.is_file():fail('Missing manifest fragment: '+ref)
        if source.stat().st_size!=part['bytes'] or sha256(source)!=part['sha256']:fail('Manifest fragment hash/size mismatch: '+ref)
        data=load_json(source)
        if not isinstance(data,dict) or set(data)!={'assets','cases'} or not isinstance(data['assets'],list) or not isinstance(data['cases'],list):fail('Unexpected manifest fragment fields')
        manifest.setdefault('assets',[]).extend(data['assets']);manifest.setdefault('cases',[]).extend(data['cases'])
    return manifest

def validate_manifest(manifest):
    if not isinstance(manifest,dict):fail('Manifest must be an object')
    if manifest.get('schema')!='rmcs-fixed-input-relocation-v1':fail('Unsupported manifest schema')
    if set(manifest.get('profiles',{}))!={'t2','t3b'}:fail('Expected the two explicitly frozen actor profiles')
    ids=set();logical=set()
    for a in manifest.get('assets',[]):
        if not isinstance(a,dict) or not isinstance(a.get('id'),str) or a['id'] in ids:fail('Invalid/duplicate asset id')
        ids.add(a['id'])
        if not isinstance(a.get('path'),str) or a['path'] in logical:fail('Invalid/duplicate logical asset path')
        logical.add(a['path'])
        if not re.fullmatch(r'[0-9a-f]{64}',str(a.get('sha256',''))):fail('Invalid asset SHA256: '+a['id'])
        if type(a.get('bytes')) is not int or a['bytes']<0:fail('Invalid asset byte count: '+a['id'])
        if not isinstance(a.get('profiles'),list) or not a['profiles'] or any(x not in ('t2','t3b') for x in a['profiles']):fail('Invalid profile selection')
    if not ids:fail('Empty asset manifest')
    for profile in manifest['profiles'].values():
        if not isinstance(profile,dict) or profile.get('actor_asset') not in ids:fail('Unknown actor asset')
    for key in ['model_asset','executor_asset','config_asset','loader_asset']:
        if manifest.get(key) not in ids:fail('Unknown required runtime asset: '+key)
    cases=manifest.get('cases',[])
    if len(cases)!=3 or len({c['name'] for c in cases})!=3:fail('Expected all three frozen cases')
    for case in cases:
        if case['actor_asset'] not in ids or len(case['frame_assets'])!=901:fail('Incomplete case assets')
        if case['ticks']!=2501:fail('Wrong frozen tick count')
        if any(x not in ids for x in case['frame_assets'].values()):fail('Unknown frame asset')

def verify(manifest,workspace_root,runtime_root,profile):
    validate_manifest(manifest)
    if profile not in manifest['profiles']:fail('Unsupported actor profile')
    if not Path(workspace_root).is_dir():fail('Missing workspace root: '+str(workspace_root))
    if not Path(runtime_root).is_dir():fail('Missing runtime root: '+str(runtime_root))
    selected=[a for a in manifest['assets'] if profile in a['profiles']]
    paths={};records=[];errors=[]
    for asset in selected:
        path=resolve_reference(asset['path'],workspace_root,runtime_root)
        if not path.is_file():errors.append({'id':asset['id'],'path':asset['path'],'error':'MISSING_FILE','obtain':asset.get('obtain','See dependency list')});continue
        if path.stat().st_size!=asset['bytes']:errors.append({'id':asset['id'],'path':asset['path'],'error':'SIZE_MISMATCH'});continue
        actual=sha256(path)
        if actual!=asset['sha256']:errors.append({'id':asset['id'],'path':asset['path'],'error':'SHA256_MISMATCH','expected':asset['sha256'],'actual':actual});continue
        paths[asset['id']]=path;records.append({'id':asset['id'],'logical_path':asset['path'],'resolved_path':str(path),'sha256':actual,'bytes':asset['bytes']})
    if errors:fail(json.dumps({'dependency_errors':errors},ensure_ascii=False))
    required={manifest[k] for k in ['model_asset','executor_asset','config_asset','loader_asset']}|{manifest['profiles'][profile]['actor_asset']}
    for case in manifest['cases']:required.add(case['actor_asset']);required.update(case['frame_assets'].values())
    if not required.issubset(paths):fail('Required assets omitted by profile selection')
    case_reports=[]
    for case in manifest['cases']:
        count=0;seen=set()
        with gzip.open(paths[case['actor_asset']],'rt',encoding='utf-8') as f:
            for line in f:
                original=strict_loads(line);request=original['request'];n=request['control_time_ns']
                if type(n)is not int or n!=count*10_000_000:fail(f'Invalid/nonmonotonic control time in {case["name"]} tick {count}')
                if 'observation_replay' in request:fail('Numeric injection is not the fixed PNG contract')
                frame=request.get('frame')
                if frame:
                    frame_id=frame['frame_id']
                    if type(frame_id)is not int:fail('Frame id must be an integer')
                    name=f'{frame_id:06}.png'
                    if name not in case['frame_assets']:fail('Unregistered image request '+name)
                    seen.add(name)
                count+=1
        if count!=case['ticks'] or len(seen)!=901:fail('Incomplete request/image sequence: '+case['name'])
        case_reports.append({'case':case['name'],'ticks':count,'unique_pngs':len(seen)})
    # Verify relative model lookup without editing original config bytes.
    config=paths[manifest['config_asset']];model=paths[manifest['model_asset']]
    model_lines=[line.strip().split(':',1)[1].strip() for line in config.read_text().splitlines() if line.strip().startswith('model_location:')]
    if model_lines!=['../models/shenzhen-0526.onnx'] or (config.parent/model_lines[0]).resolve()!=model:fail('Config-to-model relocation is not the original relative relationship')
    return paths,{'status':'PASS_RELOCATION_DRY_RUN','profile':profile,'assets_verified':len(records),'bytes_verified':sum(x['bytes'] for x in records),'cases':case_reports,'files':records,'actor_executed':False,'renderer_executed':False,'network_used':False,'limits':['Hash/path verification only; no new-host ABI, inference equivalence, closed-loop qualification or score is asserted.','Runtime closure is the exact archived host reference. Missing/different files block rather than silently substituting versions.']}


def prepare_input_archives(manifest,archives_root,workspace_root,runtime_root,profile):
    """Whitelist import from explicitly supplied, hash-locked private archives."""
    validate_manifest(manifest);catalog={a['filename']:a for a in manifest.get('archives',[])}
    selected=[a for a in manifest['assets'] if profile in a['profiles'] and 'source_archive' in a];pending=[]
    for a in selected:
        dst=resolve_reference(a['path'],workspace_root,runtime_root)
        if dst.exists():
            if not dst.is_file() or dst.stat().st_size!=a['bytes'] or sha256(dst)!=a['sha256']:fail('Existing input differs; refusing overwrite: '+a['id'])
        else:pending.append(a)
    opened={}
    try:
        # Verify all necessary ZIP identities before importing any member.
        for name in sorted({a['source_archive'] for a in pending}):
            if name not in catalog or Path(name).name!=name:fail('Invalid archive reference: '+name)
            record=catalog[name];path=resolve_reference(name,archives_root,archives_root)
            if not path.is_file():fail('Missing input archive: '+name+'; download the existing private Library file listed in ARCHIVE_INPUTS.md')
            if path.stat().st_size!=record['bytes'] or sha256(path)!=record['sha256']:fail('Archive hash/size mismatch: '+name)
            opened[name]=zipfile.ZipFile(path)
        for a in pending:
            z=opened[a['source_archive']];name=a['source_member']
            if Path(name).is_absolute() or '..' in Path(name).parts or len([n for n in z.namelist() if n==name])!=1:fail('Invalid/duplicate archive member: '+name)
            item=z.getinfo(name)
            if item.is_dir() or item.file_size!=a['bytes'] or ((item.external_attr>>16)&0o170000)==0o120000:fail('Unexpected member type/size: '+name)
            data=z.read(name)
            if hashlib.sha256(data).hexdigest()!=a['sha256']:fail('Archive member SHA256 mismatch: '+name)
            dst=resolve_reference(a['path'],workspace_root,runtime_root);dst.parent.mkdir(parents=True,exist_ok=True)
            with dst.open('xb') as f:f.write(data)
            if a['role']=='native_actor':dst.chmod(0o755)
        return {'imported_files':len(pending),'existing_matching_files':len(selected)-len(pending),'archives_verified':len(opened)}
    finally:
        for z in opened.values():z.close()

def make_request(original,case,paths):
    request=copy.deepcopy(original['request']);request['time_s']=original['time_s']
    frame=request.get('frame')
    if frame:frame['image']['path']=str(paths[case['frame_assets'][f'{frame["frame_id"]:06}.png']])
    if 'observation_replay' in request:fail('Numeric injection refused')
    return request

def replay(manifest,paths,profile,output):
    """Explicit opt-in only; never called by --dry-run. No physics/GT/rescoring."""
    actor=paths[manifest['profiles'][profile]['actor_asset']]
    loader=paths[manifest['loader_asset']];runtime_lib=loader.parent
    env={'PATH':os.defpath,'LANG':'C.UTF-8','OMP_NUM_THREADS':'1','OPENBLAS_NUM_THREADS':'1','MKL_NUM_THREADS':'1','AUTOAIM_CONFIG':str(paths[manifest['config_asset']]),'LD_LIBRARY_PATH':str(runtime_lib)}
    results=[]
    for case in manifest['cases']:
        run=output/case['name'];run.mkdir();(run/'tracking_mode').write_text('multi_ekf\n');hasher=hashlib.sha256();count=0
        args=[str(loader),'--library-path',str(runtime_lib),str(actor),str(paths[manifest['executor_asset']])]
        with (run/'stderr.log').open('w') as err,(run/'responses.jsonl').open('w') as saved:
            proc=subprocess.Popen(args,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=err,text=True,cwd=run,env=env)
            selector=selectors.DefaultSelector();selector.register(proc.stdout,selectors.EVENT_READ)
            try:
                with gzip.open(paths[case['actor_asset']],'rt',encoding='utf-8') as f:
                    for line in f:
                        original=strict_loads(line);request=make_request(original,case,paths)
                        proc.stdin.write(json.dumps(request,allow_nan=False)+'\n');proc.stdin.flush()
                        if not selector.select(timeout=30):fail('Native response timeout')
                        response_line=proc.stdout.readline(2*1024*1024)
                        if not response_line or not response_line.endswith('\n'):fail('Missing/oversize native response')
                        response=strict_loads(response_line)
                        if set(response)!=set(manifest['native_response_fields']):fail('Native response key set changed')
                        encoded=canonical(response);hasher.update(encoded.encode());saved.write(response_line);count+=1
                proc.stdin.close();code=proc.wait(timeout=30)
                if code!=0:fail(f'Native actor exit {code}')
            finally:
                selector.close()
                if proc.poll() is None:proc.terminate();proc.wait(timeout=10)
        got=hasher.hexdigest();expected=case['canonical_response_sha256'][profile]
        result={'case':case['name'],'ticks':count,'canonical_response_sha256':got,'expected_sha256':expected,'exact_native_responses':got==expected};results.append(result)
        (run/'result.json').write_text(json.dumps(result,indent=2)+'\n')
        if count!=2501 or got!=expected:fail('Fixed-input equality failed; preserve '+str(run))
    return {'status':'PASS_FIXED_INPUT_ONLY_NOT_NEW_PLATFORM_CLOSED_LOOP_QUALIFICATION','results':results,'renderer_executed':False}

def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--manifest',type=Path,default=Path(__file__).with_name('INPUT_MANIFEST.json'))
    parser.add_argument('--archives-root',type=Path,help='Optional directory of downloaded original private Library ZIPs; import only registered members')
    parser.add_argument('--workspace-root',required=True,type=Path)
    parser.add_argument('--runtime-root',required=True,type=Path)
    parser.add_argument('--profile',choices=['t2','t3b'],default='t3b')
    parser.add_argument('--output',required=True,type=Path)
    mode=parser.add_mutually_exclusive_group(required=True);mode.add_argument('--dry-run',action='store_true');mode.add_argument('--run-replay',action='store_true')
    args=parser.parse_args(argv)
    if args.output.exists():parser.error('Output already exists; use a new directory to preserve every result')
    args.output.mkdir(parents=True)
    try:
        manifest=load_manifest(args.manifest);import_report=None
        if args.archives_root:
            args.workspace_root.mkdir(parents=True,exist_ok=True);args.runtime_root.mkdir(parents=True,exist_ok=True)
            import_report=prepare_input_archives(manifest,args.archives_root,args.workspace_root,args.runtime_root,args.profile)
        paths,report=verify(manifest,args.workspace_root,args.runtime_root,args.profile)
        if import_report:report['archive_import']=import_report
        report['manifest_sha256']=sha256(args.manifest);report['entry_sha256']=sha256(__file__)
        (args.output/'verification.json').write_text(json.dumps(report,indent=2)+'\n')
        if args.run_replay:report=replay(manifest,paths,args.profile,args.output);(args.output/'replay_result.json').write_text(json.dumps(report,indent=2)+'\n')
        print(json.dumps({k:v for k,v in report.items() if k!='files'},ensure_ascii=False));return 0
    except (ReproductionError,OSError,ValueError,KeyError,RuntimeError,zipfile.BadZipFile,subprocess.SubprocessError) as e:
        error={'status':'REJECTED','error':str(e),'actor_execution_requested':args.run_replay}
        (args.output/'failure.json').write_text(json.dumps(error,indent=2)+'\n');print(json.dumps(error,ensure_ascii=False),file=sys.stderr);return 2
if __name__=='__main__':sys.exit(main())
