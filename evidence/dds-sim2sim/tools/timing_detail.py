import json
from pathlib import Path
import numpy as np
root=Path('/home/ivy/robotics/FALCON-deploy');base=root/'evidence/dds-sim2sim';rows=[];waits=[]
for line in (base/'M-dds-600-001/timing.jsonl').open():
 r=json.loads(line)
 if r.get('kind')=='timing':rows.append(r)
 elif r.get('kind')=='pacer':waits.append(r)
def longest(mask):
 top=cur=0
 for x in mask:
  cur=cur+1 if x else 0;top=max(cur,top)
 return top
starts=np.array([r['actual_start'] for r in rows]);period=np.diff(starts);idx=int(np.argmax(period))+1;prev=rows[idx-1];row=rows[idx]
late=[r['complete']>r['planned_release']+.02 for r in rows if r['planned_release'] is not None]
r=dict(qualifying_source='Formal run_session whole_control_cycle summary remains authoritative; wrapper completion excludes final measurement row enqueue.',intervals_gt20ms=int(sum(period>.02)),longest_consecutive_intervals_gt20ms=longest(period>.02),wrapper_completion_misses=sum(late),longest_consecutive_wrapper_completion_misses=longest(late),pacer_skipped_periods=sum(r['skipped_periods'] for r in waits),longest_consecutive_pacer_waits_skipping=longest([r['skipped_periods']>0 for r in waits]),actual_start_span_s=float(starts[-1]-starts[0]),ideal_span_s=float((len(starts)-1)*.02),span_minus_nominal_ms=float((starts[-1]-starts[0]-(len(starts)-1)*.02)*1000),largest_interval=dict(one_based_cycle=idx+1,elapsed_s=float(starts[idx]-starts[0]),interval_ms=float(period[idx-1]*1000),previous_wrapper_compute_ms=(prev['complete']-prev['actual_start'])*1000,previous_complete_to_current_planned_release_ms=(row['planned_release']-prev['complete'])*1000,current_start_lateness_ms=(row['actual_start']-row['planned_release'])*1000,current_wrapper_compute_ms=(row['complete']-row['actual_start'])*1000,next_interval_ms=None if idx+1==len(rows) else float((starts[idx+1]-starts[idx])*1000)))
(base/'timing-detail.json').write_text(json.dumps(r,indent=2));print(json.dumps(r,indent=2))
