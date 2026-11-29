#!/usr/bin/env python3
"""Offline extrema from actual A/M controller inputs, never a dynamics replay.

Run only AFTER the serial experiments finish:
  .venv/bin/python /tmp/falcon-round3-new-extrema.py \
    M600=evidence/dds-sim2sim/M-dds-600-001 \
    M60=evidence/dds-sim2sim/M-motion-002 \
    A=evidence/dds-sim2sim/A-motion-001 --out <new-directory> [--plots]

M: pair input.state141 and cycle by their identical Engine time. A: state_q is
capture_inference's exact rl_inference argument. command_dq is NEVER actual dq.
Actual PD comes only from the SAME physics row's pd_q_before/pd_dq_before and
pd_request/ctrl. Adjacent physics data never fills missing control-input dq.
Only compact arrays are retained; JSONL histories/observations are streamed away.
No deployment/SDK imports, DDS, physics stepping or system configuration changes.
"""
from __future__ import annotations
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
from typing import Any

import numpy as np
import yaml

DEFAULT_CONFIG = Path('/home/ivy/robotics/FALCON-deploy/sim2real/config/g1/g1_29dof_falcon.yaml')


def plain(x):
    if isinstance(x, dict): return {str(k): plain(v) for k,v in x.items()}
    if isinstance(x, (tuple,list)): return [plain(v) for v in x]
    if isinstance(x, np.ndarray): return plain(x.tolist())
    if isinstance(x, np.generic): return plain(x.item())
    if isinstance(x, float) and not math.isfinite(x): return None
    return x


def dump(path, obj):
    with Path(path).open('x') as stream:
        json.dump(plain(obj),stream,indent=2,allow_nan=False); stream.write('\n')


def vec(value, width):
    try:
        result=np.asarray(value,dtype=float).reshape(-1)
        return result.copy() if len(result)==width else None
    except (TypeError,ValueError): return None


def scalar(value):
    try: return float(value) if value is not None else math.nan
    except (TypeError,ValueError): return math.nan


def read_small(path, default=None):
    try: return json.loads(Path(path).read_text())
    except (OSError,ValueError): return default


def stream_jsonl(path, status):
    path=Path(path); status.update(path=str(path),available=path.is_file(),rows=0,invalid_lines=0)
    if not path.is_file(): return
    before=path.stat(); digest=hashlib.sha256()
    with path.open('rb') as stream:
        for lineno,line in enumerate(stream,1):
            digest.update(line)
            try:
                row=json.loads(line)
                if not isinstance(row,dict): raise ValueError('non-object')
            except (ValueError,UnicodeError):
                status['invalid_lines']+=1; continue
            status['rows']+=1; yield lineno,row
    after=path.stat()
    status.update(sha256=digest.hexdigest(),bytes=after.st_size,
                  stable_during_read=(before.st_size==after.st_size and before.st_mtime_ns==after.st_mtime_ns))


def matrix(rows,key,width=29):
    return np.asarray([r[key] if r.get(key) is not None else np.full(width,np.nan)
                       for r in rows],dtype=float).reshape(len(rows),width)


def segments(mask):
    edges=np.diff(np.r_[False,mask,False].astype(int))
    return list(zip(np.flatnonzero(edges==1).tolist(),np.flatnonzero(edges==-1).tolist()))


def threshold_samples(series,times,index,thresholds,mask):
    result={}
    for threshold in thresholds:
        exceeded=mask & np.isfinite(series) & (np.abs(series)>threshold)
        spans=segments(exceeded)
        event=next(((a,b) for a,b in spans if a<=index<b),None)
        def span_detail(span):
            if span is None: return None
            a,b=span
            return dict(first_row_index_0based=a,last_row_index_0based=b-1,
                        first_elapsed_s=times[a],last_elapsed_s=times[b-1],
                        observed_first_to_last_span_s=times[b-1]-times[a],
                        count=b-a,nominal_50Hz_sample_support_s=(b-a)*.02,
                        largest_gap_between_samples_s=float(np.nanmax(np.diff(times[a:b]))) if b-a>1 else 0.)
        result[str(threshold)]=dict(total_exceeding_samples=int(exceeded.sum()),
                                    event_episode=span_detail(event),
                                    longest_by_count=span_detail(max(spans,key=lambda s:s[1]-s[0]) if spans else None))
    return result


def load_controls(path, variant, origin, status):
    rows=[]; pending=None
    status.update(unpaired_cycle=0,overwritten_unpaired_input=0,input_cycle_time_mismatch=0,
                  discarded_rows_without_command=0,actual_input_velocity_missing=0,fault_records=[])
    for lineno,j in stream_jsonl(path,status):
        if variant=='M':
            if j.get('kind')=='fault':
                status['fault_records'].append({k:j.get(k) for k in ['time','reason','sent','history_commits']});continue
            if j.get('kind')=='input':
                if pending is not None: status['overwritten_unpaired_input']+=1
                pending=j; continue
            if j.get('kind')!='cycle': continue
            target=vec(j.get('target'),29)
            if target is None:
                status['discarded_rows_without_command']+=1; pending=None; continue
            matching=pending is not None and pending.get('time')==j.get('time')
            if pending is None: status['unpaired_cycle']+=1
            elif not matching: status['input_cycle_time_mismatch']+=1
            state=vec(pending.get('state'),141) if matching else None
            absolute=scalar(j.get('time'))
            row=dict(source_line=lineno,source_cycle_index=j.get('history_commits'),
                     absolute_time_s=absolute,elapsed_s=absolute-origin if origin is not None else math.nan,
                     phase=j.get('phase','UNKNOWN'),target=target,
                     q=None if state is None else state[7:36].copy(),
                     dq=None if state is None else state[42:71].copy(),
                     raw_target=vec(j.get('raw_target'),29),raw_action=vec(j.get('raw_action'),29),
                     reference=vec(j.get('reference'),14),kp=vec(j.get('kp'),29),kd=vec(j.get('kd'),29),
                     takeover_pending=j.get('takeover_pending'),takeover_steps=j.get('takeover_steps'),
                     input_sequence=pending.get('sequence') if matching else None,
                     input_tick=pending.get('tick') if matching else None,
                     input_received_at=pending.get('received_at') if matching else None,
                     events=pending.get('events',[]) if matching else [],crc=None,
                     send_before=None,send_after=None)
            pending=None
        else:
            target=vec(j.get('command_q'),29)
            if target is None:
                status['discarded_rows_without_command']+=1; continue
            # state metadata/latest receiver array is deliberately not used.
            # command_dq is a commanded velocity, not the measured joint speed.
            absolute=scalar(j.get('start_ns'))/1e9
            row=dict(source_line=lineno,source_cycle_index=j.get('i'),absolute_time_s=absolute,
                     elapsed_s=scalar(j.get('elapsed')),phase=j.get('phase','UNKNOWN'),target=target,
                     q=vec(j.get('state_q'),29),dq=None,
                     raw_target=None,raw_action=vec(j.get('raw_action'),29),
                     reference=vec(j.get('reference'),14),kp=vec(j.get('command_kp'),29),kd=vec(j.get('command_kd'),29),
                     takeover_pending=None,takeover_steps=None,input_sequence=None,input_tick=None,
                     input_received_at=None,events=j.get('events',[]),crc=j.get('command_crc'),
                     send_before=scalar(j.get('write_start_ns'))/1e9,
                     send_after=scalar(j.get('write_end_ns'))/1e9)
            status['actual_input_velocity_missing']+=1
        rows.append(row)
    status['trailing_input_without_cycle']=pending is not None
    if pending is not None:
        state=vec(pending.get('state'),141)
        status['last_uncommitted_input']=dict(time=pending.get('time'),elapsed_s=scalar(pending.get('time'))-origin if origin is not None else None,sequence=pending.get('sequence'),tick=pending.get('tick'),q=None if state is None else state[7:36],dq=None if state is None else state[42:71],events=pending.get('events'))
    return rows


def analyze_control(label,path,cfg,thresholds):
    names=cfg['dof_names']; origin=None
    try: origin=float((path/'control-start').read_text())
    except (OSError,ValueError): pass
    variant='A' if (path/'A-control.jsonl').is_file() else 'M'
    trace=path/f'{variant}-control.jsonl'; trace_status={}
    rows=load_controls(trace,variant,origin,trace_status)
    times=np.array([r['elapsed_s'] for r in rows]); target=matrix(rows,'target'); q=matrix(rows,'q')
    dq=matrix(rows,'dq'); error=target-q
    delta=np.vstack([np.full((1,29),np.nan),np.diff(target,axis=0)]) if rows else np.empty((0,29))
    active=np.array([r['phase']=='ACTIVE' for r in rows],dtype=bool)
    event_refs=[]; csv_windows=[]

    def event(index,axis,metric,scope_mask):
        r=rows[index]
        def at(key):
            a=r.get(key); return None if a is None else a[axis]
        value=error[index,axis] if metric=='tracking_error' else delta[index,axis]
        item=dict(row_index_0based=int(index),source_line=r['source_line'],source_cycle_index=r['source_cycle_index'],
                  elapsed_s=r['elapsed_s'],absolute_time_s=r['absolute_time_s'],phase=r['phase'],
                  joint_index_0based=int(axis),joint_name=names[axis],metric=metric,
                  signed_value_rad=value,abs_value_rad=abs(value),target_rad=at('target'),
                  previous_command_target_rad=target[index-1,axis] if index else None,
                  actual_control_input_q_rad=at('q'),actual_control_input_dq_rad_s=at('dq'),
                  raw_policy_target_rad=at('raw_target'),raw_onnx_action_axis=at('raw_action'),
                  ik_reference14_rad=r['reference'],kp=at('kp'),kd=at('kd'),
                  takeover_pending=r['takeover_pending'],takeover_steps=r['takeover_steps'],
                  actual_pd_torque_at_control_input=None,
                  actual_pd_torque_scope='Unavailable at controller-input sampling time; see separately timestamped physics data. No tau_est substitution.',
                  threshold_error_samples=threshold_samples(error[:,axis],times,index,thresholds,scope_mask))
        event_refs.append((item,index,axis)); return item

    def maximum(values,mask,metric):
        valid=mask[:,None] & np.isfinite(values)
        if not np.any(valid): return None
        i,j=np.unravel_index(np.argmax(np.where(valid,np.abs(values),-np.inf)),values.shape)
        return event(int(i),int(j),metric,mask)

    def window(name,mask):
        result=dict(name=name,command_rows=int(mask.sum()),actual_input_q_rows=int(np.sum(mask & np.isfinite(q).all(axis=1))),
                    maximum_target_step=maximum(delta,mask,'target_step'),maximum_tracking_error=maximum(error,mask,'tracking_error'))
        return result

    allmask=np.ones(len(rows),dtype=bool)
    result=dict(label=label,path=str(path),variant=variant,controller_trace=trace_status,
                conditions=read_small(path/'spec.json',{}),input_events=read_small(path/'inputs.json',[]),
                controller_input_scope='M exact paired Engine snapshot; A exact state_q passed to rl_inference. Physical post-step qpos is never substituted.',
                A_actual_input_dq_available=False if variant=='A' else None,
                command_rows=len(rows),actual_input_q_rows=int(np.isfinite(q).all(axis=1).sum()),
                actual_input_dq_rows=int(np.isfinite(dq).all(axis=1).sum()),
                elapsed_origin_monotonic_s=origin,global_extrema=window('all_logged_commands',allmask),
                common_takeover_window=window('ACTIVE and 11.1 <= elapsed < 11.6',active & (times>=11.1) & (times<11.6)),
                common_pre_pause_window=window('ACTIVE and 11.6 <= elapsed < 30.0',active & (times>=11.6) & (times<30.0)))
    result['common_pre_pause_window']['scope_note']='Time window only; special scenarios include intended height/waist/hand changes, so this is not necessarily constant-command steady state.'
    starts=np.flatnonzero(active & ~np.r_[False,active[:-1]])
    episodes=[]
    for n,start in enumerate(starts):
        stop=next((i for i in range(int(start)+1,len(rows)) if not active[i]),len(rows))
        mask=(np.arange(len(rows))>=start)&(np.arange(len(rows))<stop)
        episode=dict(first_active_elapsed_s=times[start],first_active_step=maximum(delta,(np.arange(len(rows))==start),'target_step'),
                     first_active_tracking_error=maximum(error,(np.arange(len(rows))==start),'tracking_error'),
                     first_500ms=window('first ACTIVE start <= elapsed < start+0.5',mask & (times<times[start]+.5)),
                     join=None)
        if variant=='M':
            join=next((i for i in range(int(start),stop) if rows[i]['takeover_pending'] is False and (rows[i]['takeover_steps'] or 0)>0),None)
            if join is not None:
                raw=rows[join].get('raw_target')
                clipped=None if raw is None else np.clip(raw,np.asarray(cfg['motor_pos_lower_limit_list']),np.asarray(cfg['motor_pos_upper_limit_list']))
                difference=None if clipped is None else float(np.max(np.abs(target[join]-clipped)))
                episode['join']=dict(status='RECORDED_COMPLETE',elapsed_s=times[join],elapsed_since_first_active_s=times[join]-times[start],
                                     accepted_takeover_steps=rows[join]['takeover_steps'],
                                     max_target_minus_joint_clipped_raw_target_rad=difference,
                                     raw_target_match_at_1e_minus6=difference<=1e-6 if difference is not None else None,
                                     maximum_during_recorded_takeover=window('first ACTIVE through recorded join inclusive',mask & (np.arange(len(rows))<=join)))
            else: episode['join']=dict(status='NO_COMPLETE_TAKEOVER_RECORD',maximum_during_recorded_takeover=window('ACTIVE episode until last available row',mask))
        else:
            episode['join']=dict(status='NO_BLEND_STATUS_IN_ORIGINAL_TRACE',note='A upstream target is sent without M software blend; no synthetic convergence flag is invented.')
        episodes.append(episode)
    result['active_episodes']=episodes
    # Preserve the final accepted command and its remaining policy gap. The next
    # faulting input may have no ONNX candidate/command at all, so it stays separate.
    if np.any(active):
        last=int(np.flatnonzero(active)[-1]); raw=rows[last].get('raw_target')
        clipped=None if raw is None else np.clip(raw,np.asarray(cfg['motor_pos_lower_limit_list']),np.asarray(cfg['motor_pos_upper_limit_list']))
        gap=None if clipped is None else clipped-target[last]
        axis=int(np.argmax(np.abs(gap))) if gap is not None else (int(np.nanargmax(np.abs(error[last]))) if np.isfinite(error[last]).any() else 0)
        attempted=None if clipped is None or not last else clipped-target[last-1]
        result['last_active_command']=dict(event=event(last,axis,'tracking_error',allmask),
            selected_axis_reason='largest remaining gap to joint-clipped raw policy target' if gap is not None else 'largest available control-input tracking error',
            target29=target[last],actual_input_q29=q[last],actual_input_dq29=dq[last],raw_policy_target29=raw,
            joint_clipped_raw_policy_target29=clipped,remaining_gap_raw_clipped_minus_target29=gap,
            previous_accepted_target29=target[last-1] if last else None,
            attempted_policy_step_from_previous_target29=attempted,
            accepted_target_step29=delta[last],raw_onnx_action29=rows[last].get('raw_action'),
            largest_remaining_gap_joint=names[axis] if gap is not None else None,
            largest_remaining_gap_rad=abs(gap[axis]) if gap is not None else None,
            axes_whose_final_attempted_policy_step_exceeded_0p2=[names[j] for j in np.flatnonzero(np.abs(attempted)>.2+1e-8)] if attempted is not None else None,
            note='Last accepted ACTIVE command; a subsequent faulting input is separate and no new candidate is fabricated.')
    summary=read_small(path/'summary.json',{}) or {}; controller=summary.get('controller') or {}; detail=controller.get('result') or {}
    sim=read_small(path/'sim.json',{}) or {}
    result['recorded_experiment_outcome']=dict(experiment_status=summary.get('experiment_status'),
        controller_status=detail.get('status',controller.get('status')),controller_reason=detail.get('reason'),
        controller_cycles=detail.get('cycles'),sent=detail.get('sent'),failed_cycles=detail.get('failed_cycles'),
        sim_status=sim.get('status'),sim_fall=sim.get('fall'),sim_final_height_m=sim.get('final_height'),
        sim_all_5ms_torque_clip_steps=sim.get('torque_clip_steps'),
        note='Source availability is not experiment PASS. A physical process continuing after a controller FAULT is not successful closed-loop control.')
    if result['conditions'].get('support') in ('elastic','elastic-original'):
        result['support_recovery_interpretation_guard']='Compare actual support forces and both A/M release trajectories. A M 50-cycle join failure during free-fall recovery is a new behavior boundary; do not describe it solely as a new protection exposing an old flaw. Residual nonzero support after the release flag is not unsupported recovery.'
    # Only selected rows need receipt CRC/send-call boundaries, not another full
    # copy of every timing state141. Command occurrence remains ambiguous when
    # payload CRC and targets repeat, and is explicitly not a latency estimate.
    selected_indices={i for _,i,_ in event_refs}
    by_commit={rows[i]['source_cycle_index']:i for i in selected_indices}
    timing_status={}
    if variant=='M':
        for _,j in stream_jsonl(path/'timing.jsonl',timing_status):
            if j.get('kind')!='timing' or j.get('steps') not in by_commit: continue
            i=by_commit[j['steps']]; receipt=j.get('receipt'); send=j.get('send_times')
            if isinstance(receipt,dict): rows[i]['crc']=receipt.get('crc')
            if isinstance(send,dict):
                rows[i]['send_before']=scalar(send.get('sdk_call_before'));rows[i]['send_after']=scalar(send.get('sdk_call_after'))
        result['selected_rows_timing_trace']=timing_status
    for item,i,j in event_refs:
        item['command_crc']=rows[i].get('crc');item['send_call_before_s']=rows[i].get('send_before');item['send_call_after_s']=rows[i].get('send_after')
    # Each tuple supplies one narrow CSV window around a real extremum. Repeated
    # events at the same row/axis are deduplicated, without writing full histories.
    for i,j in sorted({(i,j) for _,i,j in event_refs}):
        csv_windows.append((i,j))
    return result,rows,times,target,q,dq,error,delta,event_refs,csv_windows


def physics_details(row,axis,origin):
    def at(key,width=29):
        a=vec(row.get(key),width);return None if a is None else a[axis]
    absolute=scalar(row.get('physics_apply_at',row.get('time')))
    return dict(physics_apply_at=absolute,physics_sample_at=row.get('physics_sample_at'),
                elapsed_s=absolute-origin if origin is not None else row.get('elapsed'),sim_time_s=row.get('sim_time'),
                command_crc=row.get('command_crc'),applied_command_rx_at=row.get('applied_command_rx_at'),
                command_age_s=row.get('command_age_s'),support=row.get('support'),
                target_rad=at('target'),actual_before_step_q_rad=at('pd_q_before'),
                actual_before_step_dq_rad_s=at('pd_dq_before'),kp=at('kp'),kd=at('kd'),
                recorded_pd_request_Nm=at('pd_request'),recorded_clipped_ctrl_Nm=at('ctrl'),
                actuator_force_after_step_Nm=at('actuator_force'),height_after_step_m=row.get('height'),
                contact_force_after_step_N=row.get('contact_force'),
                measurement_scope='One sampled physical substep: target/gains, before-step q/dq, recorded request/ctrl. Height/contact/actuator_force are after mj_step. Not controller-input dq.')


def add_physics(path,result,rows,event_refs,cfg,thresholds):
    status={}; origin=result['elapsed_origin_monotonic_s'];errors=[];times=[];best=None;best_value=-1.
    nearest={};matching={}
    release=float(result['conditions'].get('release_at',math.nan)); boundary={'before_release':None,'first_after_release':None,'first_positive_foot_force_after_release':None,'last_physics':None,'nearest_fault':None}
    after_count=0;nonzero_support_count=0;missing_support_count=0;post_heights=[];clip_count=0;clip_axes=np.zeros(29,dtype=int);max_support=0.
    fault_times=[scalar(f.get('time')) for f in result['controller_trace'].get('fault_records',[])];fault_at=next((t for t in reversed(fault_times) if np.isfinite(t)),None);nearest_fault_distance=math.inf
    for _,row in stream_jsonl(path/'physics.jsonl',status):
        if row.get('kind')!='physics': continue
        target=vec(row.get('target'),29);q=vec(row.get('pd_q_before'),29)
        if target is None or q is None: continue
        error=target-q;absolute=scalar(row.get('physics_apply_at',row.get('time')))
        elapsed=absolute-origin if origin is not None else scalar(row.get('elapsed'))
        qpos=vec(row.get('qpos'),36);qvel=vec(row.get('qvel'),35)
        support_force=vec(row.get('applied_support_force'),3)
        forces=row.get('contact_force') if isinstance(row.get('contact_force'),dict) else {}
        foot_force=sum(max(0.,scalar(forces.get(side,0.))) for side in ('left','right'))
        request=vec(row.get('pd_request'),29);ctrl=vec(row.get('ctrl'),29)
        clipped=np.abs(request-ctrl)>1e-6 if request is not None and ctrl is not None else np.zeros(29,dtype=bool)
        clip_count+=int(np.any(clipped));clip_axes+=clipped.astype(int)
        if support_force is not None:max_support=max(max_support,float(np.linalg.norm(support_force)))
        context=dict(physics_apply_at=absolute,elapsed_s=elapsed,loop_elapsed_before_step_s=row.get('elapsed'),
            support_flag=row.get('support'),support_kind=row.get('support_kind'),height_after_step_m=row.get('height'),
            root_velocity_after_step_m_s=None if qvel is None else qvel[:3],
            rpy_after_step_rad=row.get('rpy'),foot_normal_force_after_step_N=forces,foot_contact_counts_after_step=row.get('contact_count'),
            positive_foot_normal_force_detected=foot_force>0.,applied_support_force_N=support_force,
            before_pd_max_abs_tracking_error_rad=float(np.nanmax(np.abs(error))) if np.isfinite(error).any() else None,
            torque_clipped_axes=[cfg['dof_names'][j] for j in np.flatnonzero(clipped)],
            recorded_pd_request29_Nm=request,recorded_ctrl29_Nm=ctrl,
            pd_q_before29=vec(row.get('pd_q_before'),29),pd_dq_before29=vec(row.get('pd_dq_before'),29),target29=target)
        boundary['last_physics']=context
        # support is the actual bridge gate; force values establish whether the
        # gate really removed support (elastic-original can retain residual force).
        if row.get('support') is True:boundary['before_release']=context
        elif row.get('support') is False:
            if boundary['first_after_release'] is None:boundary['first_after_release']=context
            after_count+=1
            if support_force is None:missing_support_count+=1
            elif np.linalg.norm(support_force)>1e-6:nonzero_support_count+=1
            height=scalar(row.get('height'))
            if np.isfinite(height):post_heights.append(height)
            if foot_force>0 and boundary['first_positive_foot_force_after_release'] is None:boundary['first_positive_foot_force_after_release']=context
        if fault_at is not None and abs(absolute-fault_at)<nearest_fault_distance:
            nearest_fault_distance=abs(absolute-fault_at);boundary['nearest_fault']=dict(context,physics_minus_fault_time_s=absolute-fault_at)
        errors.append(error);times.append(elapsed)
        if np.isfinite(error).any():
            axis=int(np.argmax(np.where(np.isfinite(error),np.abs(error),-np.inf)));value=float(abs(error[axis]))
            if value>best_value:
                best_value=value;best=(len(errors)-1,axis,physics_details(row,axis,origin),error[axis])
        for _,i,axis in event_refs:
            key=(i,axis);control=rows[i];distance=abs(absolute-control['absolute_time_s'])
            if key not in nearest or distance<nearest[key][0]:
                details=physics_details(row,axis,origin)
                details['physics_minus_control_input_time_s']=absolute-control['absolute_time_s']
                details['recorded_crc_matches']=None if control.get('crc') is None else row.get('command_crc')==control['crc']
                nearest[key]=(distance,details)
            if key in matching: continue
            send=scalar(control.get('send_before'))
            if not np.isfinite(send):send=control['absolute_time_s']
            if not send<=absolute<=send+.25: continue
            if control.get('crc') is not None and row.get('command_crc')!=control['crc']:continue
            if not np.allclose(target,control['target'],rtol=0,atol=1e-6):continue
            gains_match=True
            for field in ('kp','kd'):
                physical=vec(row.get(field),29);expected=control.get(field)
                if physical is None or expected is None or not np.allclose(physical,expected,rtol=0,atol=1e-6):gains_match=False
            if not gains_match:continue
            details=physics_details(row,axis,origin)
            details.update(physics_minus_control_input_time_s=absolute-control['absolute_time_s'],
                           physics_minus_send_call_before_s=absolute-send,
                           association_scope='First sampled row after send-call start (within250ms) with equal target/PD and CRC when available. Repeated payloads cannot establish unique packet occurrence. Not a one-way transport latency.')
            matching[key]=details
    result['support_release_and_recovery']=dict(planned_release_elapsed_s=release,
        boundary_records=boundary,post_release_sampled_rows=after_count,
        post_release_samples_with_nonzero_applied_support_force=nonzero_support_count,
        post_release_samples_missing_support_force=missing_support_count,
        recorded_support_removal_status='NONZERO_RESIDUAL_SUPPORT' if nonzero_support_count else 'ZERO_IN_ALL_RECORDED_POST_RELEASE_SAMPLES' if after_count and not missing_support_count else 'UNAVAILABLE',
        maximum_recorded_support_force_norm_N=max_support,
        post_release_min_height_m=min(post_heights) if post_heights else None,
        post_release_max_height_m=max(post_heights) if post_heights else None,
        sampled_physics_rows_with_torque_clip=clip_count,sampled_torque_clip_counts_by_axis=dict(zip(cfg['dof_names'],clip_axes.tolist())),
        note='Only recorded 20ms physics rows are counted here; sim_all_5ms_torque_clip_steps is the complete bridge counter. Positive foot normal force is a recorded contact indicator; scalar logs omit contact pair identities, so they do not uniquely prove floor contact. Support flag alone does not prove force removal.')
    result['physics_trace']=status
    for item,i,axis in event_refs:
        item['nearest_physics_record']=nearest.get((i,axis),(None,None))[1]
        item['first_matching_payload_physics_record']=matching.get((i,axis))
    if best is None:
        result['physics_before_pd_extremum']=dict(status='UNAVAILABLE',note='No actual before-PD state vectors; post-step qpos is not substituted.')
        return
    matrix_error=np.asarray(errors); times=np.asarray(times);index,axis,details,value=best
    details.update(sample_index_0based=index,joint_index_0based=axis,joint_name=cfg['dof_names'][axis],
                   signed_tracking_error_rad=value,abs_tracking_error_rad=abs(value),
                   threshold_error_samples=threshold_samples(matrix_error[:,axis],times,index,thresholds,np.ones(len(times),dtype=bool)))
    result['physics_before_pd_extremum']=details


def write_window_csv(path,label,rows,times,error,delta,windows,names,halfwidth):
    fields=['event_row_index','event_elapsed_s','window_joint','source_row_index','source_line','elapsed_s','phase',
            'target_rad','actual_control_input_q_rad','actual_control_input_dq_rad_s','target_minus_input_q_rad',
            'target_step_rad','raw_target_rad','raw_onnx_action_axis','reference14_rad','kp','kd','takeover_pending','takeover_steps']
    with path.open('x',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=fields);writer.writeheader()
        for center,axis in windows:
            for i in np.flatnonzero(np.abs(times-times[center])<=halfwidth):
                r=rows[i]
                def at(key):return None if r.get(key) is None else r[key][axis]
                row=dict(event_row_index=center,event_elapsed_s=times[center],window_joint=names[axis],
                         source_row_index=int(i),source_line=r['source_line'],elapsed_s=times[i],phase=r['phase'],
                         target_rad=at('target'),actual_control_input_q_rad=at('q'),actual_control_input_dq_rad_s=at('dq'),
                         target_minus_input_q_rad=error[i,axis],target_step_rad=delta[i,axis],raw_target_rad=at('raw_target'),
                         raw_onnx_action_axis=at('raw_action'),reference14_rad=json.dumps(plain(r['reference']),separators=(',',':')),
                         kp=at('kp'),kd=at('kd'),takeover_pending=r['takeover_pending'],takeover_steps=r['takeover_steps'])
                writer.writerow(plain(row))


def plot_comparison(out,plotdata):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(2,2,figsize=(12,7),layout='constrained')
    for label,times,error,delta in plotdata:
        def rowmax(a):
            valid=np.isfinite(a).any(axis=1);value=np.full(len(a),np.nan)
            if np.any(valid):value[valid]=np.nanmax(np.abs(a[valid]),axis=1)
            return value
        e=rowmax(error);d=rowmax(delta)
        for col,(lo,hi) in enumerate([(11.0,12.0),(11.6,30.0)]):
            mask=(times>=lo)&(times<hi)
            axes[0,col].plot(times[mask],e[mask],label=label,linewidth=1)
            axes[1,col].plot(times[mask],d[mask],label=label,linewidth=1)
    for col in range(2):
        axes[0,col].set_title('Common takeover window' if col==0 else 'Common pre-pause window')
        axes[1,col].set_xlabel('Experiment elapsed [s]')
        for row in range(2):axes[row,col].grid(alpha=.2);axes[row,col].legend(fontsize=7)
    axes[0,0].set_ylabel('Max |target - actual policy input q| [rad]');axes[1,0].set_ylabel('Max |transmitted target step| [rad]')
    fig.suptitle('Actual controller inputs: A dq remains unavailable; physical PD has a separate time boundary')
    target=out/'actual-control-input-comparison.png';fig.savefig(target,dpi=160);plt.close(fig)
    return str(target)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runs',nargs='+',help='RUN_DIR or LABEL=RUN_DIR; each directory is read only')
    parser.add_argument('--out',type=Path,required=True,help='New output directory; no overwrite')
    parser.add_argument('--config',type=Path,default=DEFAULT_CONFIG)
    parser.add_argument('--thresholds',nargs='+',type=float,default=[.1,.25,.5,.9])
    parser.add_argument('--window-halfwidth',type=float,default=.5)
    parser.add_argument('--plots',action='store_true')
    args=parser.parse_args()
    if args.out.exists():parser.error('Use a new --out directory; existing evidence is never overwritten')
    if not math.isfinite(args.window_halfwidth) or args.window_halfwidth<0 or any(t<0 or not math.isfinite(t) for t in args.thresholds):parser.error('Finite nonnegative windows/thresholds required')
    cfg=yaml.safe_load(args.config.read_text())
    if len(cfg['dof_names'])!=29:parser.error('Config must preserve the 29-axis order')
    parsed=[]
    for text in args.runs:
        label,path=text.split('=',1) if '=' in text else (Path(text).name,text)
        if not label or Path(label).name!=label:parser.error('Labels must be single safe path components')
        parsed.append((label,Path(path).resolve()))
    if len({label for label,_ in parsed})!=len(parsed):parser.error('Run labels must be unique')
    args.out.mkdir(parents=True,exist_ok=False)
    outputs=[];plots=[]
    for label,path in parsed:
        result,rows,times,target,q,dq,error,delta,events,windows=analyze_control(label,path,cfg,args.thresholds)
        add_physics(path,result,rows,events,cfg,args.thresholds)
        result['threshold_duration_scope']='Discrete sample counts and first-to-last elapsed span only; count*20ms is separately labelled nominal sample support, not measured continuous threshold duration.'
        result['source_status']='INCOMPLETE' if any(s.get('invalid_lines',0) or s.get('stable_during_read') is False for s in [result['controller_trace'],result['physics_trace'],result.get('selected_rows_timing_trace',{})]) else 'AVAILABLE' if rows else 'UNAVAILABLE'
        csvpath=args.out/f'{label}-extrema-windows.csv'
        write_window_csv(csvpath,label,rows,times,error,delta,windows,cfg['dof_names'],args.window_halfwidth)
        result['extrema_window_csv']=str(csvpath)
        dump(args.out/f'{label}-extrema.json',result)
        outputs.append(result)
        if args.plots:plots.append((label,times,error,delta))
        print(json.dumps(dict(run=label,source_status=result['source_status'],commands=len(rows),output=str(args.out/f'{label}-extrema.json'))),flush=True)
    document=dict(schema_version=1,probe_source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                  config_source=str(args.config.resolve()),config_sha256=hashlib.sha256(args.config.read_bytes()).hexdigest(),
                  unchanged_joint_order=cfg['dof_names'],runs=outputs,
                  semantics=dict(control_error='transmitted target minus exact q passed to policy inference / Engine candidate',
                                 A_dq='Unrecorded at exact inference input; null. command_dq is never treated as actual dq.',
                                 physics_error='target minus pd_q_before in the same sampled physics row',
                                 physics_torque='recorded pd_request and ctrl in that same row; never prior tau_est',
                                 windows='Half-open common windows, ACTIVE only; global extrema include every recorded transmitted command with available exact input q.',
                                 plot='Optional; no physics stepping or SDK imports.'))
    if args.plots:document['comparison_plot']=plot_comparison(args.out,plots)
    dump(args.out/'extrema-comparison.json',document)


if __name__=='__main__':main()
