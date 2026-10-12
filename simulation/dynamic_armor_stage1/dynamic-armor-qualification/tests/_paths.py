from pathlib import Path
import os,sys
HERE=Path(__file__).resolve().parents[1]
BASE=Path(os.environ.get("DYNAMIC_BASE_ROOT",HERE.parent/"autoaim-benchmark-repro-timing-v4-latest")).resolve()
sys.path[:0]=[str(HERE),str(BASE),str(BASE/"vendor")]
