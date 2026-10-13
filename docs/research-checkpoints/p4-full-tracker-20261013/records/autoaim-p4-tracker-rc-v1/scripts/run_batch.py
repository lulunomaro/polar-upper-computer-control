if not __debug__:raise SystemExit('Refuses -O/-OO before imports/output')
from pathlib import Path
import json,hashlib,subprocess,sys,argparse
R=Path(__file__).resolve().parents[1]
def main():
 p=argparse.ArgumentParser();p.add_argument('--mode',choices=['RI','RC'],required=True);a=p.parse_args()
 seal=hashlib.sha256((R/'PRE_RUN_SEAL.json').read_bytes()).hexdigest();streams=json.loads((R/'EVALUATION_INPUTS.json').read_text())['streams'];records=[]
 out=R/('BATCH_'+a.mode+'.json')
 if out.exists():raise SystemExit('Batch result exists')
 for s in streams:
  cmd=[sys.executable,str(R/'scripts/run.py'),'--source-seal',seal,'--stream',s['name'],'--mode',a.mode]
  subprocess.run(cmd,check=True);r=json.loads((R/'runs'/s['name']/a.mode/'RESULT.json').read_text());records.append(r)
 with out.open('x')as f:json.dump({'mode':a.mode,'source_seal_sha256':seal,'streams':records,'all_complete':len(records)==11},f,indent=2);f.write('\n')
if __name__=='__main__':main()
