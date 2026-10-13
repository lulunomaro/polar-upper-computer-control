if not __debug__:raise SystemExit('Refuses -O/-OO before imports/output')
import gzip,hashlib,os,signal,subprocess,threading
def invoke(command,stdin,stdout,events,env):
 child=None;cancelled=None;thread=None;record={'pump_errors':[]};previous={s:signal.getsignal(s)for s in [signal.SIGINT,signal.SIGTERM]}
 def cancelled_error(sig):raise RuntimeError('Cancelled signal '+str(sig))
 def handler(sig,frame):
  nonlocal cancelled
  cancelled=sig
  if child is not None:cancelled_error(sig)
 def kill(sig):
  if child is not None:
   try:os.killpg(child.pid,sig)
   except ProcessLookupError:pass
 def pump(pipe):
  h=hashlib.sha256();n=0
  try:
   with events.open('xb')as disk,gzip.GzipFile(fileobj=disk,mode='wb',filename='',mtime=0,compresslevel=1)as z:
    while True:
     b=pipe.read(65536)
     if not b:break
     h.update(b);n+=len(b);z.write(b)
   record.update(raw_stderr_sha256=h.hexdigest(),raw_stderr_bytes=n)
  except BaseException as e:record['pump_errors'].append(repr(e))
  finally:pipe.close()
 for sig in previous:signal.signal(sig,handler)
 try:
  child=subprocess.Popen(command,stdin=stdin,stdout=stdout,stderr=subprocess.PIPE,env=env,cwd=events.parent,start_new_session=True)
  thread=threading.Thread(target=pump,args=(child.stderr,),daemon=True);thread.start()
  if cancelled:cancelled_error(cancelled)
  try:record['exit']=child.wait(timeout=90)
  except subprocess.TimeoutExpired:record['timeout']=True;kill(signal.SIGTERM)
  if 'exit'not in record:
   try:record['exit']=child.wait(timeout=2)
   except subprocess.TimeoutExpired:kill(signal.SIGKILL);record['exit']=child.wait(timeout=2)
 finally:
  for sig in previous:signal.signal(sig,signal.SIG_IGN)
  try:
   kill(signal.SIGKILL)
   if child is not None:child.wait(timeout=2)
   if thread is not None:
    thread.join(timeout=5);record['pump_joined']=not thread.is_alive()
  finally:
   for sig,h in previous.items():signal.signal(sig,h)
 return record
