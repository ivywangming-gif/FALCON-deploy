"""Isolated raw-message follow-up; restore before last-PD physics falls.

Only remaps experiment publication times. No controller restart, in-memory
commands, production mutation, threshold change, or fabricated source timestamp.
"""
import sys
from pathlib import Path
root=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(root))
from scripts import dds_sim2sim as experiment
original=experiment.remote_scenario
def schedule(name):
    rows=original(name)
    if name=='dropout':
        for row in rows:
            if row['at']==20:row['at']=19.16
            elif row['at']==21:row['at']=19.36
            elif row['at']==22:row['at']=19.56
            elif row['at']==22.2:row['at']=19.76
    return rows
experiment.remote_scenario=schedule
if __name__ == '__main__':
    raise SystemExit(experiment.main())
