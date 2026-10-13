"""Bind the selected virtualenv, interpreter and importable dependency files.

This is a local execution identity, not a lock over the OS, GPU driver or kernel.
Bytecode caches are not trusted: entry uses -I -B and an absent cache prefix.
No package installation, network access or rendering occurs here.
"""
from pathlib import Path
import hashlib,importlib.metadata,json,os,subprocess,sys,sysconfig
HERE=Path(__file__).resolve().parent
CACHE_PREFIX=HERE/'bytecode_cache_must_not_exist'
def require(value,message):
 if not value:raise ValueError(message)
def digest(path):
 h=hashlib.sha256()
 with Path(path).open('rb') as f:
  for chunk in iter(lambda:f.read(1024*1024),b''):h.update(chunk)
 return h.hexdigest()
def command(root=None):
 root=Path(root) if root is not None else HERE/'runtime'
 require(not CACHE_PREFIX.exists(),'Dedicated no-bytecode cache prefix must not exist')
 return [str(root/'.venv/bin/python'),'-I','-B','-X','pycache_prefix='+str(CACHE_PREFIX)]
def require_current():
 require(sys.flags.isolated==1 and sys.flags.dont_write_bytecode==1 and not sys.flags.optimize,'Use runtime_entry.py: isolated non-optimized Python without bytecode reads/writes')
 require(sys.pycache_prefix==str(CACHE_PREFIX) and not CACHE_PREFIX.exists(),'Unexpected or existing bytecode cache prefix')
 require(Path(sys.prefix).resolve()==(HERE/'runtime/.venv').resolve(),'Wrong active virtualenv')
def tree_files(root,*,exclude=()):
 root=Path(root).resolve();result={}
 for p in sorted(root.rglob('*')):
  rel=p.relative_to(root)
  if any(x in rel.parts for x in ('__pycache__',*exclude)):continue
  if p.is_dir():
   require(not p.is_symlink(),'Import directory symlinks are not supported: '+str(p));continue
  if p.is_file():result[str(p)]={'sha256':digest(p),'resolved_path':str(p.resolve())}
 return result
def probe():
 require_current();pure=Path(sysconfig.get_path('purelib')).resolve();plat=Path(sysconfig.get_path('platlib')).resolve()
 require(pure==plat,'Distinct purelib/platlib not supported by this execution identity')
 venv=(HERE/'runtime/.venv').resolve();cfg=venv/'pyvenv.cfg';require('include-system-site-packages = false' in cfg.read_text(),'System site-packages must be disabled')
 stdlib=Path(sysconfig.get_path('stdlib')).resolve();python_zip=stdlib.parent/('python'+str(sys.version_info.major)+str(sys.version_info.minor)+'.zip')
 allowed_paths={str(stdlib),str(stdlib/'lib-dynload'),str(pure),str(python_zip)}
 require(set(str(Path(p).resolve()) for p in sys.path)==allowed_paths,'Unexpected Python import search path')
 files=tree_files(pure);files.update(tree_files(stdlib,exclude=('site-packages',)))
 if python_zip.exists():
  require(python_zip.is_file(),'Python archive import path is not a file');files[str(python_zip)]={'sha256':digest(python_zip),'resolved_path':str(python_zip.resolve())}
 for p in (cfg,Path(sys.executable).resolve()):files[str(p)]={'sha256':digest(p),'resolved_path':str(p.resolve())}
 # Shared libpython can sit outside the standard-library tree.
 lib=Path(sysconfig.get_config_var('LIBDIR'))/str(sysconfig.get_config_var('LDLIBRARY'))
 if lib.is_file():files[str(lib)]={'sha256':digest(lib),'resolved_path':str(lib.resolve())}
 packages=sorted([{'name':d.metadata['Name'],'version':d.version,'metadata_root':str(Path(d.locate_file('')).resolve())} for d in importlib.metadata.distributions()],key=lambda x:x['name'].lower())
 require(all(x['metadata_root']==str(pure) for x in packages),'Package metadata escaped selected venv')
 return {'schema':'dynamic-python-runtime-identity-v1','venv_path':str(venv),'venv_link':os.readlink(HERE/'runtime/.venv') if (HERE/'runtime/.venv').is_symlink() else None,'executable_path':str(Path(sys.executable).resolve()),'python_version':sys.version,'cache_tag':sys.implementation.cache_tag,'stdlib_path':str(Path(sysconfig.get_path('stdlib')).resolve()),'site_packages_path':str(pure),'isolated_import_paths':[str(Path(p).resolve()) for p in sys.path],'python_archive_present':python_zip.exists(),'packages':packages,'files':files,'execution_flags':['-I','-B','-X pycache_prefix=<absent project cache prefix>'],'scope':'Interpreter, stdlib excluding system site-packages, selected venv importable files and package metadata. OS dynamic dependencies, driver/kernel, and hardware are outside this Python identity.'}
def capture():
 completed=subprocess.run(command()+[str(Path(__file__).resolve()),'--probe'],check=True,capture_output=True,text=True)
 return json.loads(completed.stdout)
if __name__=='__main__':
 if sys.argv[1:]!=['--probe']:raise SystemExit('Internal --probe only; use runtime_entry.py for execution')
 print(json.dumps(probe(),sort_keys=True))
