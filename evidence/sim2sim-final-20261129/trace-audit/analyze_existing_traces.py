#!/usr/bin/env python3
"""Read-only analysis of c30fee2's retained JSONL/SDK profile; no SDK import.

No dynamics replay or new timing experiment: exact old timestamps are preserved.
Missing timestamps cannot be reconstructed as measured quantities.
"""
from __future__ import annotations
import bisect
import csv
import hashlib
import json
from pathlib import Path
import sys
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[3]
OUT = Path(__file__).resolve().parent
TRACE = ROOT/'evidence/linux-x86_64/M-sim/Msim600.jsonl'
PROFILE = ROOT/'evidence/linux-x86_64/M-final-runtime-stress/M600final.profile.json'
PEER = ROOT/'evidence/linux-x86_64/M-final-runtime-stress/M600final.peer.json'
CFG = yaml.safe_load((ROOT/'sim2real/config/g1/g1_29dof_falcon.yaml').read_text())
NAMES = CFG['dof_names']

def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda:f.read(1024*1024),b''): h.update(b)
    return h.hexdigest()

def stats(a):
    a=np.asarray(a,dtype=float)
    return dict(n=len(a),min=float(a.min()),p50=float(np.quantile(a,.5)),p95=float(np.quantile(a,.95)),p99=float(np.quantile(a,.99)),p999=float(np.quantile(a,.999)),max=float(a.max()),mean=float(a.mean()))

def runs(mask):
    d=np.diff(np.r_[False,mask,False].astype(int)); return list(zip(np.flatnonzero(d==1).tolist(),np.flatnonzero(d==-1).tolist()))

def event_at(i,data,previous=True):
    i=int(i)
    p,c,s,raw=data[i]
    target=np.asarray(c['target']);q=np.asarray(p['joint_position']);dq=np.asarray(p['joint_velocity']);kp=np.asarray(c['kp']);kd=np.asarray(c['kd']);request=kp*(target-q)-kd*dq;eff=np.asarray(CFG['motor_effort_limit_list'])
    actual_first=np.clip(request,-eff,eff)
    return dict(cycle_1based=i+1,joint_error_max=int(np.argmax(abs(target-q))),phase=c['phase'],sim_time_s=p['sim_time'],time=p['time'],support=p['support'],takeover_pending=c['takeover_pending'],takeover_steps=c['takeover_steps'],target=target.tolist(),q=q.tolist(),dq=dq.tolist(),kp=kp.tolist(),kd=kd.tolist(),pd_request_first_substep=request.tolist(),actual_first_substep_recomputed=actual_first.tolist(),previous_last_substep_actual_from_input=s['state'][0][77:106],original29_action=c['raw_action'][0],reference14=c['reference'][0],raw_target=c['raw_target'],foot_contacts=p['foot_contacts'],height=p['height'],roll=p['roll'],pitch=p['pitch'],recent_nonempty_input=raw)

# Retain the small needed per-cycle state only, not 575x histories.
data=[];metadata=None;inp=cy=raw=None
for line in TRACE.open():
    j=json.loads(line);k=j['kind']
    if k=='metadata':metadata=j
    elif k=='input':inp=j
    elif k=='cycle':
        cy={k:j[k] for k in ['phase','target','raw_target','raw_action','reference','kp','kd','takeover_pending','takeover_steps']}
    elif k=='raw_input' and j['keyboard']:raw=j
    elif k=='physics':data.append((j,cy,{'state':[inp['state'][0][0:]]},raw))
q=np.array([x[0]['joint_position'] for x in data]);dq=np.array([x[0]['joint_velocity'] for x in data]);target=np.array([x[1]['target'] for x in data]);errors=target-q;delta=np.vstack([np.zeros(29),np.diff(target,axis=0)]);sim=np.array([x[0]['sim_time'] for x in data]);err_flat=int(np.argmax(abs(errors)));ei,ej=np.unravel_index(err_flat,errors.shape);di,dj=np.unravel_index(int(np.argmax(abs(delta))),delta.shape)
trajectory=[]
for i in range(max(0,ei-30),min(len(data),ei+70)):
    e=event_at(i,data);trajectory.append(e)
with (OUT/'takeover-error-window.csv').open('w') as f:
    cols=['cycle','sim_time','phase','joint','target','actual','velocity','error','pd_request','actual_first_substep','previous_actual_last_substep','raw_action','takeover_pending','takeover_steps','height','roll','pitch']
    w=csv.DictWriter(f,fieldnames=cols);w.writeheader()
    for e in trajectory:
        for j in [3,4,9,10,18,20,25,27]:
            w.writerow(dict(cycle=e['cycle_1based'],sim_time=e['sim_time_s'],phase=e['phase'],joint=NAMES[j],target=e['target'][j],actual=e['q'][j],velocity=e['dq'][j],error=e['target'][j]-e['q'][j],pd_request=e['pd_request_first_substep'][j],actual_first_substep=e['actual_first_substep_recomputed'][j],previous_actual_last_substep=e['previous_last_substep_actual_from_input'][j],raw_action=e['original29_action'][j],takeover_pending=e['takeover_pending'],takeover_steps=e['takeover_steps'],height=e['height'],roll=e['roll'],pitch=e['pitch']))
maximum=event_at(ei,data);maximum.update(joint_index=int(ej),joint_name=NAMES[ej],error_rad=float(abs(errors[ei,ej])))
maximum_delta=event_at(di,data);maximum_delta.update(joint_index=int(dj),joint_name=NAMES[dj],delta_rad=float(delta[di,dj]),previous_target=float(target[di-1,dj]),current_target=float(target[di,dj]))
durations={}
for th in [.9,.5,.25,.1]:
    rr=runs(abs(errors[:,ej])>th);span=next((a,b) for a,b in rr if a<=ei<b)
    durations[str(th)]={'total_count':int(np.sum(abs(errors[:,ej])>th)),'event_start_sim_s':float(sim[span[0]]),'event_end_last_sample_sim_s':float(sim[span[1]-1]),'event_count':span[1]-span[0],'sample_support_duration_s':.02*(span[1]-span[0]),'longest_episode_s':max((b-a)*.02 for a,b in rr)}
maxdelta_durations={}
for th in [.3,.1]:
    rr=runs(abs(errors[:,dj])>th);span=next((a,b) for a,b in rr if a<=di<b)
    maxdelta_durations[str(th)]={'event_start_sim_s':float(sim[span[0]]),'event_end_last_sample_sim_s':float(sim[span[1]-1]),'event_count':span[1]-span[0],'sample_support_duration_s':.02*(span[1]-span[0])}
closedloop={}
for v in 'AEM':
    n=ROOT/f'evidence/linux-x86_64/closedloop-frozen/closed-loop-{v}.npz'
    z=np.load(n);qe=z['qpos'][:,7:];te=z['targets'];er=te-qe
    i,j=np.unravel_index(int(np.argmax(abs(er))),er.shape)
    dd=np.vstack([np.zeros(29),np.diff(te,axis=0)]); ii,jj=np.unravel_index(int(np.argmax(abs(dd))),dd.shape)
    matched={}
    for a,b,label in [(550,575,'takeover_first500ms'),(550,600,'takeover_first1s'),(575,min(900,len(te)),'active_11p5_to18s_before_stop')]:
        i0,j0=np.unravel_index(int(np.argmax(abs(er[a:b]))),er[a:b].shape);i0+=a
        matched[label]=dict(rad=float(abs(er[i0,j0])),time_s=i0*.02,joint=NAMES[j0])
    closedloop[v]=dict(matched_active_windows=matched,artifact=str(n.relative_to(ROOT)),same_as_M600_scenario=False,note='Initial .04sin perturbation, support removed at11s, commands differ; only compare A/E/M within this 32s run',rows=len(te),max_error=dict(rad=float(abs(er[i,j])),time_s=i*.02,index=int(j),joint=NAMES[j],target=float(te[i,j]),actual=float(qe[i,j])),max_target_delta=dict(rad=float(abs(dd[ii,jj])),time_s=ii*.02,index=int(jj),joint=NAMES[jj]))
summary=dict(source_trace=str(TRACE.relative_to(ROOT)),sha256=sha(TRACE),model_sha256=metadata['model_sha256'],rows=len(data),maximum_tracking_error=maximum,error_duration=durations,maximum_target_delta=maximum_delta,max_delta_tracking_duration=maxdelta_durations,torque_scope='Requested and clipped torque at FIRST upcoming .005s substep exactly recomputed from trace q/dq and new target/PD. Input tau_est is LAST previous substep actual torque, not this new command. Actual remaining 3 future substeps and contact forces were not logged; cannot retrospectively claim their values.',prior_32s_AEM=closedloop)
(OUT/'motion-extrema-summary.json').write_text(json.dumps(summary,indent=2,default=lambda x:x.item())+'\n')
# SDK profile: all measurement estimates are labelled, no epoch invented.
j=json.loads(PROFILE.read_text());rows=j['cycles']; raw=j['raw_seconds'];starts=np.array([x['started_at'] for x in rows]);period=np.diff(starts); phase=(starts-starts[0])-np.arange(len(starts))*.02
complete=np.array(raw['complete_with_sampler_s']);completed=starts+complete;anchordead=starts[0]+(np.arange(len(starts))+1)*.02
actualstate=[];latestin=None; sdktrace=ROOT/'evidence/linux-x86_64/M-final-runtime-stress/M600final-trace.jsonl'
for line in sdktrace.open():
    x=json.loads(line)
    if x['kind']=='input':actualstate.append((x['sequence'],x['received_at'],x['time']))
assert len(actualstate)==len(rows)
stateage=np.array([a[2]-a[1] for a in actualstate]); inputtimes=np.array([a[2] for a in actualstate]);
# C++ write happens inside send_s after final_gate_s. Interval bound, not point timestamp.
send_before=np.array([starts[i]+r['timing']['end_to_end_s']-r['timing']['send_s'] for i,r in enumerate(rows)])
send_after=np.array([starts[i]+r['timing']['end_to_end_s'] for i,r in enumerate(rows)])
peer=json.loads(PEER.read_text()); cmds=peer['commands'];rec=np.array([c['received_at_ns']/1e9 for c in cmds]); seq=np.array([c['sequence'] for c in cmds]);assert len(set(seq))==len(seq) and int(seq[-1])==len(rows)
missing_peer_samples=sorted(set(range(1,len(rows)+1))-set(seq))
# End-to-end starts at the supplied whole-loop started_at. Its end is just after
# send returns (two perf_counter reads), so rec-send_after is an approximate
# transport diagnostic, not an exact point write-to-receive latency.
latency_est=rec-send_after[seq-1]
latency_enter_est=rec-send_before[seq-1]
complete_cpu_est=np.array(raw['thread_cpu_with_sampler_s'])+np.array(raw['pre_engine_thread_cpu_s'])
count_runs=runs(period>.02); long=int(np.argmax(period)); maxwall=int(np.argmax(complete));gc=j['garbage_collection_events'];
timing=dict(profile=str(PROFILE.relative_to(ROOT)),profile_sha256=sha(PROFILE),count=len(rows),strict_interval_over20ms=int(np.sum(period>.02)),strict_interval_ms=stats(period*1000),over20ms_longest_consecutive=int(max(b-a for a,b in count_runs)),over25ms=int(np.sum(period>.025)),over40ms=int(np.sum(period>.04)),start_first=starts[0],start_last=starts[-1],observed_59998_grid_elapsed_s=float(starts[-1]-starts[0]),expected_elapsed_s=float((len(starts)-1)*.02),elapsed_drift_s=float(phase[-1]),reconstructed_first_start_grid_residual_ms=stats(phase*1000),reconstruction_scope='First actual loop start anchor only; original Pacer creation deadline and each sleep request/wake timestamp absent. Residual is not directly measured wakeup latency.',execution_with_sampler_ms=stats(complete*1000),completion_vs_first_start_grid_next_release_ms=stats((completed-anchordead)*1000),anchored_deadline_miss_count=int(np.sum(completed>anchordead)),feedback_age_at_engine_input_ms=stats(stateage*1000),raw_write_ms=stats(np.array(raw['sdk_raw_write_s'])*1000),sampler_postprocess_ms=stats(np.array(raw['sampler_postprocess_s'])*1000),sampler_encode_ms=stats(np.array(raw['sampler_encode_s'])*1000),engine_wall_minus_threadCPU_ms=stats(np.array(raw['engine_wall_minus_thread_cpu_s'])*1000),complete_threadCPU_estimate_ms=stats(complete_cpu_est*1000),complete_wall_minus_CPU_estimate_ms=stats((complete-complete_cpu_est)*1000),threadCPU_with_sampler_scope='Raw metric begins at Engine wrapper entry and excludes pre-engine poll/input/logging. Complete estimate adds separately measured pre_engine_thread_cpu_s; a few clock-call instructions remain unmeasured.',threadCPU_with_sampler_ms=stats(np.array(raw['thread_cpu_with_sampler_s'])*1000),peer_commands_retained=len(cmds),peer_cpp_received_sequence=peer['received_sequence'],missing_peer_retained_sequences=missing_peer_samples,peer_receive_interval_only_consecutive_seq_ms=stats(np.diff(rec)[np.diff(seq)==1]*1000),peer_receive_interval_only_consecutive_seq_over20ms=int(np.sum(np.diff(rec)[np.diff(seq)==1]>.02)),peer_poll_delay_ms=stats(np.array([c['time']-c['received_at'] for c in cmds])*1000),estimated_receive_minus_engine_send_return_ms=stats(latency_est*1000),estimated_receive_minus_engine_send_enter_ms=stats(latency_enter_est*1000),estimate_scope='Profile started_at + engine end_to_end timing approximates send return (two clock reads after send). Native receipts retain durations but no absolute write timestamp. Retained commands paired by receipt sequence minus one; four intermediate Python snapshots absent. Callback may occur before send returns, so negative return difference is possible. This is a send-call timing diagnostic, not precise one-way DDS latency.',gc_events=len(gc),max_interval_event={'next_cycle':long+2,'interval_s':float(period[long]),'preceding_compute_with_sampler_s':float(complete[long]),'following_compute_with_sampler_s':float(complete[long+1]),'following_phase_error_s':float(phase[long+1]),'previous_phase_error_s':float(phase[long]),'previous_finish_margin_to_grid_s':float(anchordead[long]-completed[long])},max_compute_event={'cycle':maxwall+1,'compute_s':float(complete[maxwall]),'phase':rows[maxwall]['phase_after'],'thread_cpu_s':float(raw['thread_cpu_with_sampler_s'][maxwall]),'pre_engine_cpu_s':float(raw['pre_engine_thread_cpu_s'][maxwall]),'whole_cpu_estimate_s':float(complete_cpu_est[maxwall]),'whole_wall_minus_cpu_estimate_s':float(complete[maxwall]-complete_cpu_est[maxwall]),'engine_wall_minus_thread_cpu_s':float(raw['engine_wall_minus_thread_cpu_s'][maxwall]),'next_interval_s':float(period[maxwall]) if maxwall<len(period) else None},missing_exact_measurements=['Pacer epoch/deadline before each release','sleep entered/returned timestamps','exact SDK Write start/return timestamps','source physical observation creation timestamp','full network send/receive latency identity without approximation','precise user scheduler vs GIL/blocking attribution'],pacer_source='sim2real/minimal/pacing.py: deadline += period, missed releases skipped, sleep(max(deadline-monotonic,0)); no relative-work cumulative drift',original_rate_source='installed loop_rate_limiters/rate_limiter.py: next_tick=perf_counter()+period after each wake; original A rate implementation reanchors to actual wake and permits accumulated wake drift')
(OUT/'timing-summary.json').write_text(json.dumps(timing,indent=2,default=lambda x:x.item())+'\n')
print(json.dumps({'max_error':{k:maximum[k] for k in ['joint_name','joint_index','sim_time_s','error_rad','phase','takeover_pending']},'max_delta':{k:maximum_delta[k] for k in ['joint_name','joint_index','sim_time_s','delta_rad','phase','takeover_pending']},'error_duration':durations,'timing':{k:timing[k] for k in ['strict_interval_over20ms','strict_interval_ms','elapsed_drift_s','reconstructed_first_start_grid_residual_ms','completion_vs_first_start_grid_next_release_ms','anchored_deadline_miss_count','feedback_age_at_engine_input_ms','estimated_receive_minus_engine_send_return_ms','max_interval_event','max_compute_event']}},default=lambda x:x.item()))
