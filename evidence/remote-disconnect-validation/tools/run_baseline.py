"""Frozen7dcb8c6 production/experiment sources with identical raw TX schedule.

Only supplies raw-message schedule through the old experiment adapter, not
Engine commands. Original frozen files are never changed.
"""
import json,sys
from pathlib import Path
BASE=Path('/home/ivy/robotics/FALCON-remote-baseline-7dcb8c6')
sys.path.insert(0,str(BASE))
from scripts import dds_sim2sim as experiment
assert Path(experiment.__file__).resolve()==BASE/'scripts/dds_sim2sim.py'
rows=json.loads(Path('/home/ivy/robotics/FALCON-deploy/evidence/remote-disconnect-validation/M-forward/spec.json').read_text())['remote_events']
experiment.remote_scenario=lambda name:rows
if __name__=='__main__':raise SystemExit(experiment.main())
