"""Deterministic validator boundary diagnosis; no source, renderer or score rerun."""
from pathlib import Path
import hashlib,json,sys,os
P=Path(os.environ.get('DYNAMIC_STAGE',str(Path(__file__).resolve().parent.parent/'autoaim-dynamic-benchmark-stage1')));sys.path.insert(0,str(P/'runtime'))
from benchmark.scoring import first_kill
rows=[]
for death in (None,21.999999999,22.,22.000000001,22.1):
 events=[] if death is None else [{'type':'death','robot_id':'blue_infantry','sim_time':death}]
 s=first_kill(events,2.,22.);independent_elapsed=death-2 if death is not None else None
 rows.append({'actual_first_death_s':death,'scoring_summary':s,'independent_unclipped_death_elapsed_s':independent_elapsed,'frozen_entry_equality_would_pass':independent_elapsed==s['time_s']})
print(json.dumps({'schema':'dynamic-entry-late-death-boundary-diagnosis-v1','source_snapshot_sha256':hashlib.sha256((P/'SOURCE_SNAPSHOT.json').read_bytes()).hexdigest(),'scope':'Synthetic timestamps test only; no benchmark episode altered or simulated','rows':rows},indent=2))
