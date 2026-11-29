"""Describe first-second startup extremes from recorded control/physics data."""
from pathlib import Path
import json,sys
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parent))
from analyze import Run
ev=Path(__file__).resolve().parents[1]
results=[]
for name in ['M-grounded-default','A-grounded-default','M-grounded-perturbed','M-grounded-upper']:
    r=Run(ev/name);window=(r.ct[1:]>=11.1)&(r.ct[1:]<12.1)
    changes=np.abs(np.diff(r.ctarget,axis=0));changes[~window]=-np.inf
    i,j=np.unravel_index(np.argmax(changes),changes.shape);i+=1
    control=dict(elapsed_s=float(r.ct[i]),axis=int(j),previous_target_rad=float(r.ctarget[i-1,j]),sent_target_rad=float(r.ctarget[i,j]),
                 abs_step_rad=float(changes[i-1,j]),sampled_q_rad=float(r.stateq[i,j]),raw_target_rad=float(r.raw_target[i,j]),
                 sent_equals_raw_this_axis=bool(abs(r.ctarget[i,j]-r.raw_target[i,j])<1e-6),
                 original_control_record=r.ctrl[i])
    cmask=(r.ct>=11.1)&(r.ct<12.1);err=np.abs(r.ctarget-r.stateq);err[~cmask]=-np.inf
    ei,ej=np.unravel_index(np.argmax(err),err.shape)
    pmask=(r.pt>=11.1)&(r.pt<12.1)
    results.append(dict(run=name,window_wall_s=[11.1,12.1],max_adjacent_sent_step=control,
                        max_sent_minus_sampled_state=dict(elapsed_s=float(r.ct[ei]),axis=int(ej),abs_error_rad=float(err[ei,ej])),
                        physical_sample_count=int(pmask.sum()),base_min_m=float(r.qpos[pmask,2].min()),
                        knee_actual_max_rad=dict(left=float(r.q[pmask,3].max()),right=float(r.q[pmask,9].max()))))
result=dict(note='Control delta/error use exact logged cycle and policy input q. Physical base/knee stats use independent50Hz samples, not identical command-time samples or all200Hz extrema.',runs=results)
serialized=json.dumps(result,indent=2,allow_nan=False,default=lambda x:x.tolist() if isinstance(x,np.ndarray) else x.item())
with (ev/'startup-extrema.json').open('x') as f:f.write(serialized+'\n')
for r in results:
    c=r['max_adjacent_sent_step'];print(r['run'],c['elapsed_s'],c['axis'],c['abs_step_rad'],c['sent_equals_raw_this_axis'],r['base_min_m'],r['knee_actual_max_rad'])
