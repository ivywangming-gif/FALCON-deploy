import json
from pathlib import Path
import numpy as np
root=Path('/home/ivy/robotics/FALCON-deploy');base=root/'evidence/dds-sim2sim';out={}
for name in ['A-special-001','M-special-001']:
 rows=[json.loads(l) for l in (base/name/'physics.jsonl').open()]
 stages={}
 for label,lo,hi in [('init_READY',10.1,11.1),('takeover',11.1,12.1),('height070',14.5,18),('height075',18.5,22),('waist',22,25),('hands',27,34)]:
  rr=[r for r in rows if lo<=r['elapsed']<hi]
  q=np.array([r['qpos'][7:] for r in rr]);target=np.array([r['target'] for r in rr]);height=np.array([r['height'] for r in rr]);stages[label]={'rows':len(rr),'height_min':float(height.min()),'height_max':float(height.max()),'height_mean':float(height.mean()),'knees_mean':q[:,[3,9]].mean(0).tolist(),'knees_min':q[:,[3,9]].min(0).tolist(),'knees_max':q[:,[3,9]].max(0).tolist(),'knees_target_mean':target[:,[3,9]].mean(0).tolist(),'arm_actual_peak_to_peak':np.ptp(q[:,15:],axis=0).tolist(),'arm_target_peak_to_peak':np.ptp(target[:,15:],axis=0).tolist()}
 out[name]=stages
# Exact failed input physical-bound diagnosis, without substituting command dq.
import yaml
cfg=yaml.safe_load((root/'sim2real/config/g1/g1_29dof_falcon.yaml').read_text());name='M-walk-command80';last=None
for line in (base/name/'M-control.jsonl').open():
 r=json.loads(line)
 if r.get('kind')=='input':last=r
state=np.array(last['state'][0]);q=state[7:36];dq=state[42:71];lo=np.array(cfg['motor_pos_lower_limit_list'])-.1;hi=np.array(cfg['motor_pos_upper_limit_list'])+.1;vel=np.array(cfg['motor_vel_limit_list']);bad=np.flatnonzero((q<lo)|(q>hi)|(abs(dq)>vel))
out['walk_command80_last_actual_input_bound_violations']=[dict(index=int(i),joint=cfg['dof_names'][i],q=float(q[i]),dq=float(dq[i]),velocity_limit=float(vel[i]),position_range_with_existing_tolerance=[float(lo[i]),float(hi[i])]) for i in bad]
(base/'selected-dynamics.json').write_text(json.dumps(out,indent=2))
print(json.dumps({k:{a:b for a,b in v.items() if a in ['height070','height075','takeover']} if isinstance(v,dict) else v for k,v in out.items()},indent=2))
