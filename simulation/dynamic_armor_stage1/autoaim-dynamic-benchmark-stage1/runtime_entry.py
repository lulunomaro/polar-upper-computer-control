"""Launch a supported entry with the selected, isolated Python environment."""
from pathlib import Path
import os,sys
HERE=Path(__file__).resolve().parent;sys.path.insert(0,str(HERE))
from python_runtime_identity import command
ALLOWED={'freeze_source_snapshot.py','qualify_native_and_freeze.py','run_dynamic_stage1.py'}
if len(sys.argv)<2 or sys.argv[1] not in ALLOWED:raise SystemExit('Choose freeze_source_snapshot.py, qualify_native_and_freeze.py or run_dynamic_stage1.py')
args=command()+[str(HERE/sys.argv[1]),*sys.argv[2:]]
os.execv(args[0],args)
