#!/usr/bin/env python3
"""Offline FALCON Sim2Sim trace analysis and qpos-only MuJoCo video replay.

This file never imports the deployment package or an SDK, creates no DDS entity,
and never steps physics. Missing or sampled traces are never labelled packet loss.
"""
from __future__ import annotations
import argparse
from collections import Counter, defaultdict, deque
import hashlib
import json
import math
import os
from pathlib import Path
import sys
import traceback

import numpy as np

DROP_LARGE = {'actor_obs', 'input', 'raw_input'}
ARRAY_KEYS = {'qpos','qvel','target','raw_target','raw_action','reference','last_policy_action','kp','kd','pd_q_before','pd_dq_before','pd_request','ctrl','actuator_force','state','state_q','state_quaternion','state_gyroscope','command_q','command_dq','command_kp','command_kd','command_tau'}


def plain(value):
    if isinstance(value, dict): return {str(k):plain(v) for k,v in value.items()}
    if isinstance(value, (list,tuple)): return [plain(v) for v in value]
    if isinstance(value, np.ndarray): return plain(value.tolist())
    if isinstance(value, np.generic): return plain(value.item())
    if isinstance(value, float) and not math.isfinite(value): return None
    return value


def dump(path, value):
    Path(path).write_text(json.dumps(plain(value), indent=2, allow_nan=False)+'\n')


def json_file(path, default=None):
    if not path or not Path(path).is_file(): return default
    try: return json.loads(Path(path).read_text())
    except (OSError, ValueError): return default


def trace(path, kinds=None, config=None):
    status={'path':str(path), 'available':Path(path).is_file(), 'records':0, 'invalid_lines':0, 'kinds':{}}
    rows=[]; counts=Counter()
    if not status['available']: return rows,status
    with Path(path).open() as stream:
        for line in stream:
            try:
                row=json.loads(line)
                if not isinstance(row,dict): raise ValueError('not an object')
            except ValueError:
                status['invalid_lines']+=1;continue
            status['records']+=1; counts[row.get('kind','A-cycle')]+=1
            if kinds is not None and row.get('kind') not in kinds: continue
            observation=row.get('actor_obs',row.get('input'))
            if isinstance(observation,list) and config:
                # Decode only the latest observation frame using the unchanged
                # YAML dimensions, sort order and scales, before dropping history.
                names=sorted(config['obs_dict']['actor_obs'])
                width=sum(config['obs_dims'][name] for name in names)
                array=np.asarray(observation,dtype=float).reshape(-1)
                if len(array)>=width and len(array)%width==0:
                    latest=array[-width:];offset=0;decoded={}
                    for name in names:
                        dim=config['obs_dims'][name]
                        if name.startswith('command_'):
                            decoded[name]=(latest[offset:offset+dim]/config['obs_scales'][name]).tolist()
                        offset+=dim
                    row['observed_policy_commands']=decoded
            for key in DROP_LARGE: row.pop(key,None)
            for key in ARRAY_KEYS:
                if key in row and isinstance(row[key],list):
                    try: row[key]=np.asarray(row[key],dtype=float)
                    except (ValueError,TypeError): pass
            rows.append(row)
    status['kinds']=dict(counts)
    return rows,status


def stats(values, *, scale=1.):
    data=np.asarray(values,dtype=float).reshape(-1)*scale
    finite=data[np.isfinite(data)]
    if not len(finite): return {'n':0}
    return {'n':len(finite),'min':float(np.min(finite)),'mean':float(np.mean(finite)),'rms':float(np.sqrt(np.mean(finite**2))),'p50':float(np.percentile(finite,50)),'p95':float(np.percentile(finite,95)),'p99':float(np.percentile(finite,99)),'max':float(np.max(finite))}


def fnum(value, default=np.nan):
    try: return float(value) if value is not None else default
    except (TypeError,ValueError): return default


def values(rows,key): return np.asarray([fnum(row.get(key)) for row in rows])


def matrix(rows,key,width=None):
    selected=[]
    for row in rows:
        try: array=np.asarray(row.get(key,[]),dtype=float).reshape(-1)
        except (ValueError,TypeError): array=np.empty(0)
        if width is None and len(array): width=len(array)
        selected.append(array)
    width=width or 0
    return np.asarray([a if len(a)==width else np.full(width,np.nan) for a in selected]) if rows else np.empty((0,width))


def transitions(time, labels):
    out=[]; previous=None
    for at,label in zip(time,labels):
        if label!=previous:
            out.append({'elapsed':float(at),'from':previous,'to':label});previous=label
    return out


def joint_peaks(q, target, times, indices, names):
    out={}
    for axis in indices:
        actual=q[:,axis];goal=target[:,axis]
        if not len(actual):continue
        out[names[axis]]={'axis':axis,'actual_min_rad':float(np.min(actual)),'actual_max_rad':float(np.max(actual)),'actual_peak_to_peak_rad':float(np.ptp(actual)),'actual_absmax_rad':float(np.max(np.abs(actual))),'actual_max_at_elapsed':float(times[np.argmax(actual)]),'received_target_min_rad':float(np.min(goal)),'received_target_max_rad':float(np.max(goal)),'received_target_peak_to_peak_rad':float(np.ptp(goal)),'received_target_absmax_rad':float(np.max(np.abs(goal))),'received_target_max_at_elapsed':float(times[np.argmax(goal)])}
    return out


def input_stages(run,events):
    """Sampled physical response by semantic-input interval, without gait claims."""
    if not run.physics:return []
    q=run.q;vel=matrix(run.physics,'qvel',35);quat=q[:,3:7];w,x,y,z=quat.T
    yaw=np.unwrap(np.arctan2(2*(w*z+x*y),1-2*(y*y+z*z)))
    force=matrix(run.physics,'applied_support_force',3)
    stages=[];names=run.config['dof_names']
    for index,event in enumerate(events):
        if event.get('kind') not in ('initialize','policy','velocity','height','waist','hand_delta','pause','shutdown'):continue
        start=float(event['at']);end=float(events[index+1]['at']) if index+1<len(events) else float(run.p_time[-1])+1e-9
        mask=(run.p_time>=start)&(run.p_time<end)
        row={'kind':event['kind'],'value':event.get('value'),'requested_interval_s':[start,end],'physical_samples':int(mask.sum())}
        if not np.any(mask):stages.append(row);continue
        selected=np.flatnonzero(mask);first,last=selected[0],selected[-1]
        world_velocity=vel[mask,:2];heading=yaw[mask];co=np.cos(heading);si=np.sin(heading)
        heading_v=np.column_stack((co*world_velocity[:,0]+si*world_velocity[:,1],-si*world_velocity[:,0]+co*world_velocity[:,1]))
        support=np.asarray([bool(run.physics[i].get('support')) for i in selected])
        row.update(observed_sample_interval_s=[float(run.p_time[first]),float(run.p_time[last])],world_xy_start_m=q[first,:2],world_xy_end_m=q[last,:2],world_xy_displacement_m=q[last,:2]-q[first,:2],world_xy_path_length_sampled_m=float(np.sum(np.linalg.norm(np.diff(q[mask,:2],axis=0),axis=1))),yaw_start_rad=float(yaw[first]),yaw_end_rad=float(yaw[last]),yaw_change_rad=float(yaw[last]-yaw[first]),world_vx_mps=stats(world_velocity[:,0]),world_vy_mps=stats(world_velocity[:,1]),horizontal_speed_mps=stats(np.linalg.norm(world_velocity,axis=1)),heading_forward_velocity_mps=stats(heading_v[:,0]),heading_lateral_velocity_mps=stats(heading_v[:,1]),height_m=stats(q[mask,2]),all_recorded_support_flags_false=bool(np.all(~support)),recorded_support_force_absmax_N=float(np.max(np.abs(force[mask]))),recorded_support_force_exactly_zero=bool(np.all(force[mask]==0)),knee_target_actual_peaks=joint_peaks(q[mask,7:],run.target[mask],run.p_time[mask],[3,9],names),arm_target_actual_peaks=joint_peaks(q[mask,7:],run.target[mask],run.p_time[mask],range(15,29),names))
        row['interpretation']='Recorded motion during this input interval. Target/actual peaks and event timing do not establish a unique cause of any real-robot squat or arm swing.'
        stages.append(row)
    return stages


def timing_rows(timing, acycles, origin):
    if acycles:
        rows=[]
        for row in acycles:
            if 'start_ns' not in row or 'end_ns' not in row: continue
            rows.append({'actual_start':row['start_ns']/1e9,'complete':row['end_ns']/1e9,'phase':row.get('phase','UNKNOWN'),'state_age_s':(row['start_ns']-row.get('state',{}).get('rx_ns',row['start_ns']))/1e9 if isinstance(row.get('state'),dict) else None,'planned_release':None,'source':'A-original-rate-no-release-trace'})
        return rows
    return timing


def match_crc(sends, receives):
    """Order-preserving FIFO by CRC, exposing same-CRC matching ambiguity.

    A callback can run inside Write. A physical transmit instant is only bounded
    by [call_before,call_after], so receive-after-call-after can be negative and
    must not be presented as a negative transport latency. Repeated CRC payloads
    are not unique sequence identifiers; no unmatched count is called packet loss.
    """
    pending=defaultdict(deque); si=0; matched=[]; unmatched_rx=[]
    sends=sorted(sends,key=lambda r:r['before']); receives=sorted(receives,key=lambda r:r['received_at'])
    tx_counts=Counter(r['crc'] for r in sends);rx_counts=Counter(r['crc'] for r in receives)
    for received in receives:
        now=received['received_at']
        while si<len(sends) and sends[si]['before']<=now:
            pending[sends[si]['crc']].append(sends[si]);si+=1
        candidates=pending.get(received['crc'])
        if not candidates:
            unmatched_rx.append(received);continue
        earliest=candidates[0];latest=candidates[-1]
        selected=candidates.popleft()
        matched.append({'crc':received['crc'],'sent_index':selected['index'],'callback_count':received.get('count'), 'received_at':now,'call_before':selected['before'],'call_after':selected['after'],'eligible_same_crc':len(candidates)+1,'fifo_lower_s':max(0.,now-selected['after']),'fifo_upper_s':max(0.,now-selected['before']),'all_eligible_lower_s':max(0.,now-latest['after']),'all_eligible_upper_s':max(0.,now-earliest['before']),'boundary':selected['boundary']})
    unmatched_sends=[*sends[si:],*(r for queue in pending.values() for r in queue)]
    return {'definition':'FIFO per CRC over observed causal send-call windows; repeated CRC can be ambiguous; unmatched observations are not a packet-loss estimate',
            'tx_observed':len(sends),'rx_callback_records':len(receives),'matched':len(matched),'tx_without_observed_match':len(unmatched_sends),'rx_without_observed_match':len(unmatched_rx),
            'repeated_crc_values_tx':sum(n>1 for n in tx_counts.values()),'repeated_crc_values_rx':sum(n>1 for n in rx_counts.values()),'ambiguous_matches':sum(r['eligible_same_crc']>1 for r in matched),
            'fifo_latency_lower_ms':stats([r['fifo_lower_s'] for r in matched],scale=1e3),'fifo_latency_upper_ms':stats([r['fifo_upper_s'] for r in matched],scale=1e3),
            'ambiguity_safe_latency_lower_ms':stats([r['all_eligible_lower_s'] for r in matched],scale=1e3),'ambiguity_safe_latency_upper_ms':stats([r['all_eligible_upper_s'] for r in matched],scale=1e3),
            'call_window_ms':stats([r['after']-r['before'] for r in sends],scale=1e3),
            'unmatched_send_examples':unmatched_sends[:5],'unmatched_callback_examples':unmatched_rx[:5]},matched


def command_sends(timing, acycles):
    sends=[];seen=set();uncertain=0;rejected=0
    for index,row in enumerate(acycles or timing):
        if acycles:
            if 'write_start_ns' not in row: continue
            if row.get('write_result') is False: rejected+=1;continue
            before=row['write_start_ns']/1e9;after=row['write_end_ns']/1e9;crc=row['command_crc'];boundary='actual Python SDK Write call'
        else:
            receipt=row.get('receipt')
            if not isinstance(receipt,dict) or not receipt.get('accepted'): 
                if isinstance(receipt,dict) and receipt.get('native_called'): rejected+=1
                continue
            window=row.get('send_times')
            if window and window.get('sdk_call_before') is not None:
                before=window['sdk_call_before'];after=window['sdk_call_after'];boundary='actual C++ transport send call including adapter validation'
                if before<row['actual_start']-1e-4: continue  # a retained last-write receipt, no new send
            else:
                if row.get('phase')=='FAULT': uncertain+=1;continue
                before=row['actual_start'];after=row['complete'];boundary='coarse full-cycle envelope; SDK call not individually logged'
                uncertain+=1
            crc=receipt.get('crc')
            if crc is None: continue
        identity=(before,after,int(crc))
        if identity in seen: continue
        seen.add(identity);sends.append({'index':index,'before':float(before),'after':float(after),'crc':int(crc),'boundary':boundary})
    return sends,{'locally_rejected_native_attempts':rejected,'coarse_or_ambiguous_records':uncertain}


def state_observations(timing,acycles):
    observed=[];seen=set()
    for row in acycles or timing:
        if acycles:
            state=row.get('state',{});rx=state.get('rx_ns');tick=state.get('tick')
            rx=None if rx is None else rx/1e9
            count=state.get('count')
        else:
            rx=row.get('snapshot_received_at');tick=row.get('snapshot_tick');count=None
        if rx is None or tick is None or (rx,tick) in seen:continue
        seen.add((rx,tick));observed.append({'received_at':rx,'tick':tick,'count':count})
    return observed


def match_states(publications, observed):
    by_tick=defaultdict(list)
    for row in publications:
        if row.get('tick') is not None:by_tick[int(row['tick'])].append(row)
    lags=[];ages=[];matched=0;ambiguous=0
    for row in observed:
        candidates=[p for p in by_tick.get(int(row['tick']),[]) if p.get('published_at',float('inf'))<=row['received_at']]
        if not candidates:continue
        matched+=1;ambiguous+=len(candidates)>1
        # Prefer most recent matching publication. Tick wrap/repetition is exposed.
        p=max(candidates,key=lambda x:x['published_at'])
        lags.append(row['received_at']-p['published_at']);ages.append(row['received_at']-p['generated_at'])
    return {'definition':'Only distinct snapshots observed by 50Hz control are matched by tick and causal publish time; this is not an all-callback trace and cannot measure DDS packet loss',
            'published_records':len(publications),'distinct_observed_snapshots':len(observed),'matched_observed_snapshots':matched,'ambiguous_tick_matches':ambiguous,
            'publish_to_observed_callback_ms':stats(lags,scale=1e3),'generation_to_observed_callback_ms':stats(ages,scale=1e3),
            'injected_generation_to_publication_ms':stats([r.get('published_at',np.nan)-r.get('generated_at',np.nan) for r in publications],scale=1e3),
            'observed_callback_counter_max':max((r.get('count') or 0 for r in observed),default=0)}


class Run:
    def __init__(self,path,shared='/home/ivy/robotics/FALCON-deploy'):
        self.path=Path(path).resolve();self.label=self.path.name;self.spec=json_file(self.path/'spec.json',{})
        import yaml
        self.config=yaml.safe_load((Path(shared)/'sim2real/config/g1/g1_29dof_falcon.yaml').read_text())
        self.result=json_file(self.path/'summary.json',{});self.sim=json_file(self.path/'sim.json',{});self.asummary=json_file(self.path/'A-control-summary.json',{})
        try:self.origin=float((self.path/'control-start').read_text())
        except (OSError,ValueError):self.origin=self.asummary.get('start_ns',0)/1e9
        self.physics,self.pstatus=trace(self.path/'physics.jsonl',{'physics'})
        timing_all,self.tstatus=trace(self.path/'timing.jsonl',{'timing','pacer'})
        self.timing=[row for row in timing_all if row.get('kind')=='timing']
        self.pacer=[row for row in timing_all if row.get('kind')=='pacer']
        self.acycles,self.astatus=trace(self.path/'A-control.jsonl',config=self.config)
        self.cycles,self.cstatus=trace(self.path/'M-control.jsonl',{'cycle','fault','shutdown','input'},self.config)
        self.commands,self.rxstatus=trace(self.path/'commands-rx.jsonl',{'command_received'})
        self.publications,self.txstatus=trace(self.path/'states-tx.jsonl',{'state_published'})
        self.variant=self.result.get('variant','A' if self.astatus['available'] else 'M')
        self.ctrl=[r for r in self.acycles if 'start_ns' in r] if self.variant=='A' else [r for r in self.cycles if r.get('kind')=='cycle']
        self.time=np.asarray([(r.get('start_ns',0)/1e9 if self.variant=='A' else r.get('time',self.origin))-self.origin for r in self.ctrl])
        self.phase=[r.get('phase','UNKNOWN') for r in self.ctrl]
        self.p_time=values(self.physics,'elapsed')
        self.times=timing_rows(self.timing,self.acycles,self.origin)
        self.matches=[];self.metrics=self.analyze()

    def analyze(self):
        metric={'path':str(self.path),'variant':self.variant,'fixture':{key:self.spec.get(key) for key in ('initial','support','release_at','seconds','command_delay_ms','state_delay_ms','delay_at')},'experiment_result':self.result,'sim_result':self.sim,
                'trace_availability':{'physics':self.pstatus,'M_timing':self.tstatus,'A_control':self.astatus,'M_control':self.cstatus,'all_command_callbacks':self.rxstatus,'all_state_publications':self.txstatus},
                'limits':['Missing trace is unavailable evidence, not packet loss.','M timing observes sampled state snapshots, not every DDS callback.','CRC is a payload checksum, not a unique command identifier.','Foot contact counts include every contact involving a foot geom; they do not independently prove foot-ground contact or gait success.','Measured timing retains the strict 20ms criterion; no tolerance or replacement PASS is introduced.','Simulation target/actual knee and arm peaks, and their relation to input events, cannot establish a unique cause of real-robot squat or arm swing.']}
        physics=self.physics
        if physics:
            q=matrix(physics,'qpos',36);target=matrix(physics,'target',29);error=target-q[:,7:]
            support=np.asarray([bool(r.get('support')) for r in physics]);request=matrix(physics,'pd_request',29);ctrl=matrix(physics,'ctrl',29);forces=matrix(physics,'actuator_force',29)
            clipped=np.any(np.abs(request-ctrl)>1e-7,axis=1)
            physical_step=np.max(np.abs(np.diff(q[:,7:],axis=0)),axis=1)
            target_step=np.max(np.abs(np.diff(target,axis=0)),axis=1)
            contact=np.asarray([[fnum(r.get('contact_force',{}).get(s)) for s in ('left','right')] for r in physics])
            rpy=matrix(physics,'rpy',2)
            metric['physics']={'sampled_rows':len(physics),'observed_elapsed_span_s':[float(self.p_time[0]),float(self.p_time[-1])], 'height_m':stats(q[:,2]),'roll_rad':stats(rpy[:,0]),'pitch_rad':stats(rpy[:,1]),'horizontal_displacement_m':float(np.linalg.norm(q[-1,:2]-q[0,:2])),
                'joint_tracking_error_rad':stats(error),'joint_tracking_rms_per_axis_rad':np.sqrt(np.nanmean(error**2,axis=0)), 'joint_tracking_absmax_per_axis_rad':np.nanmax(np.abs(error),axis=0),
                'sampled_target_step_absmax_rad':stats(target_step),'sampled_physical_joint_step_absmax_rad':stats(physical_step),'pd_clip_sampled_rows':int(clipped.sum()),'pd_clip_fraction':float(np.mean(clipped)), 'pd_request_absmax_Nm':stats(np.max(np.abs(request),axis=1)), 'actual_actuator_absmax_Nm':stats(np.max(np.abs(forces),axis=1)),
                'foot_geom_contact_force_N':{side:stats(contact[:,i]) for i,side in enumerate(('left','right'))}, 'foot_geom_contact_force_above_1N_fraction':{side:float(np.mean(contact[:,i]>1)) for i,side in enumerate(('left','right'))}, 'both_foot_geoms_force_above_1N_fraction':float(np.mean(np.all(contact>1,axis=1))),
                'recorded_command_age_ms':stats(values(physics,'command_age_s'),scale=1e3), 'sampled_apply_age_ms':stats([r.get('physics_apply_at',r.get('time',np.nan))-r['applied_command_rx_at'] for r in physics if r.get('applied_command_rx_at') is not None],scale=1e3),
                'command_age_schema':'New trace uses exact same-command physics_apply_at - applied_command_rx_at; older trace command_age_s used latest callback and is a different quantity.',
                'physics_apply_to_sample_ms':stats([r['physics_sample_at']-r['physics_apply_at'] for r in physics if r.get('physics_sample_at') is not None and r.get('physics_apply_at') is not None],scale=1e3),
                'command_counter_max_observed_in_physics':max((r.get('command_count',0) for r in physics),default=0)}
            if all('pd_q_before' in row and 'pd_dq_before' in row for row in physics):
                reconstructed=matrix(physics,'kp',29)*(target-matrix(physics,'pd_q_before',29))-matrix(physics,'kd',29)*matrix(physics,'pd_dq_before',29)
                limit=np.asarray(self.config['motor_effort_limit_list'])
                metric['physics']['same_command_pd_validation']={'zero_feedforward_reconstruction_error_Nm':stats(reconstructed-request),'effort_clipping_reconstruction_error_Nm':stats(np.clip(request,-limit,limit)-ctrl),'note':'Uses recorded pre-step q/dq and the atomic applied command. Feedforward tau is zero in the original and M policy chain; trace does not independently serialize tau. qpos is post-step and is not reused for this reconstruction.'}
            phase_index=np.searchsorted(self.time,self.p_time,side='right')-1 if len(self.time) else np.full(len(physics),-1)
            plabel=np.asarray([self.phase[max(0,i)] if len(self.phase) else 'UNKNOWN' for i in phase_index])
            byphase={}
            for phase in sorted(set(plabel)):
                mask=plabel==phase
                byphase[phase]={'sampled_rows':int(mask.sum()),'height_m':stats(q[mask,2]),'tracking_error_rad':stats(error[mask]),'pd_clip_fraction':float(np.mean(clipped[mask])),'roll_rad':stats(rpy[mask,0]),'pitch_rad':stats(rpy[mask,1])}
            metric['physics']['by_control_phase']=byphase
            metric['physics']['by_support']={}
            for enabled in (True,False):
                mask=support==enabled
                if not np.any(mask):continue
                metric['physics']['by_support'][str(enabled)]={'sampled_rows':int(mask.sum()),'span_s':[float(self.p_time[mask][0]),float(self.p_time[mask][-1])],'height_m':stats(q[mask,2]),'roll_rad':stats(rpy[mask,0]),'pitch_rad':stats(rpy[mask,1]),'tracking_error_rad':stats(error[mask]),'support_force_absmax_N':stats(np.abs(matrix(physics,'applied_support_force',3)[mask]))}
            self.error=error;self.q=q;self.target=target;self.contact=contact;self.clipped=clipped
        metric['phase_transitions']=transitions(self.time,self.phase)
        targets=matrix(self.ctrl,'command_q' if self.variant=='A' else 'target',29)
        rawtargets=matrix(self.ctrl,'command_q' if self.variant=='A' else 'raw_target',29)
        steps=np.max(np.abs(np.diff(targets,axis=0)),axis=1) if len(targets)>1 else np.empty(0)
        metric['control']={'cycles_recorded':len(self.ctrl),'phase_counts':dict(Counter(self.phase)),'transmitted_target_step_rad':stats(steps),'preblend_target_to_transmitted_rad':stats(rawtargets-targets) if len(rawtargets) else {'n':0},'events':[],'transition_windows':[]}
        events=json_file(self.path/'inputs.json',[])
        if isinstance(events,dict):events=events.get('events',[])
        metric['control']['events']=events
        metric['input_stage_physics']=input_stages(self,events)
        velocity_checks=[]
        for event_index,event in enumerate(events):
            if event.get('kind')!='velocity':continue
            end=min([float(r['at']) for r in events[event_index+1:] if r.get('kind') in ('velocity','pause','stand','shutdown')]+[float(event['at'])+.5])
            expected=np.asarray(event['value'],dtype=float)
            measured=[]
            for at,row in zip(self.time,self.ctrl):
                if not event['at']+.02<=at<end:continue
                observed=row.get('observed_policy_commands',{})
                if 'command_lin_vel' in observed and 'command_ang_vel' in observed:
                    measured.append(observed['command_lin_vel']+observed['command_ang_vel'])
            delta=np.asarray(measured)-expected if measured else np.empty((0,3))
            velocity_checks.append({'requested_at':event['at'],'expected_vx_vy_yaw':expected,'observed_frames':len(measured),'max_abs_difference':float(np.max(np.abs(delta))) if len(delta) else None,'matched_frames':int(np.sum(np.max(np.abs(delta),axis=1)<1e-6)) if len(delta) else 0})
        known_invalid=self.label=='M-motion-001'
        mismatch=any(r['observed_frames'] and r['matched_frames']!=r['observed_frames'] for r in velocity_checks)
        metric['motion_input_validation']={'status':'INVALID' if known_invalid or mismatch else 'OBSERVED_MATCH' if any(r['observed_frames'] for r in velocity_checks) else 'UNAVAILABLE', 'reason':'This exploratory run injected a neutral remote that overwrote scripted velocity; it cannot be used as walking acceptance.' if known_invalid else 'Compares shared semantic velocity against values actually encoded into latest ONNX observation; matching inputs alone does not establish gait success.', 'velocity_windows':velocity_checks}
        for event in events:
            if event.get('kind') not in ('initialize','policy','pause','shutdown'):continue
            at=event['at'];mask=(self.time>=at)&(self.time<=at+1.)
            stepmask=(self.time[1:]>=at-.02)&(self.time[1:]<=at+1.) if len(self.time)>1 else np.empty(0,dtype=bool)
            window={'kind':event['kind'],'requested_at':at,'control_rows_first_second':int(mask.sum()),'target_step_first_second_rad':stats(steps[stepmask])}
            if len(self.physics):
                pmask=(self.p_time>=at)&(self.p_time<=at+1.)
                window.update(height_first_second_m=stats(self.q[pmask,2]),tracking_error_first_second_rad=stats(self.error[pmask]))
            metric['control']['transition_windows'].append(window)
        timing=self.times
        if timing:
            actual=values(timing,'actual_start');complete=values(timing,'complete');planned=values(timing,'planned_release')
            duration=complete-actual;interval=np.diff(actual);valid=np.isfinite(planned)
            deadline=complete[valid]-planned[valid]-.02
            metric['timing']={'cycles_recorded':len(timing),'control_start_to_last_complete_s':float(complete[-1]-self.origin),'actual_execution_duration_ms':stats(duration,scale=1e3),'sampling_interval_ms':stats(interval,scale=1e3),'execution_durations_gt20ms':int(np.sum(duration>.02)), 'observed_intervals_gt20ms':int(np.sum(interval>.02)),'strict_observed_interval_criterion_pass':bool(len(interval) and np.all(interval<=.02)),'planned_release_records':int(valid.sum()),'wakeup_delay_ms':stats(actual[valid]-planned[valid],scale=1e3),'planned_completion_deadline_error_ms':stats(deadline,scale=1e3),'planned_completion_deadlines_missed':int(np.sum(deadline>0)) if np.any(valid) else None,'recorded_feedback_age_ms':stats(values(timing,'state_age_s'),scale=1e3),'feedback_age_reference':'A driver entry minus latest observed callback metadata; not a locked SDK snapshot' if self.variant=='A' else 'Actual Engine input-frame sample time minus its received_at in new schema; older wrapper snapshot-start age remains tagged by absence of state_sample_at.','age_rows_with_exact_engine_input_time':sum(row.get('state_sample_at') is not None for row in timing),'execution_boundary':'actual_start to complete recorded before analysis timing row construction/enqueue; sampler post-complete work is reflected in subsequent sampling intervals','note':'A original RateLimiter planned releases were not recorded; no synthetic release grid is substituted.' if self.variant=='A' else 'First cycle may have no planned release; only recorded releases count.'}
        if self.pacer:
            metric['pacer']={'records':len(self.pacer),'sleep_call_elapsed_ms':stats(values(self.pacer,'woke_at')-values(self.pacer,'sleep_enter'),scale=1e3),'woke_minus_planned_release_ms':stats(values(self.pacer,'woke_at')-values(self.pacer,'planned_release'),scale=1e3),'skipped_periods_total':int(np.nansum(values(self.pacer,'skipped_periods'))),'waits_with_skipped_periods':int(np.sum(values(self.pacer,'skipped_periods')>0)),'planned_release_intervals_ms':stats(np.diff(values(self.pacer,'planned_release')),scale=1e3),'note':'Actual Pacer.wait entry/return and selected absolute release; no inferred sleep instant.'}
        sends,sendmeta=command_sends(self.timing,self.acycles)
        if self.rxstatus['available']:
            communication,self.matches=match_crc(sends,self.commands)
            communication.update(sendmeta)
            callback_counts=[r['count'] for r in self.commands if 'count' in r]
            communication['callback_counter']={'records':len(callback_counts),'first':callback_counts[0] if callback_counts else None,'last':callback_counts[-1] if callback_counts else None,'nonunit_log_counter_steps':int(np.sum(np.diff(callback_counts)!=1)),'note':'A gap indicates incomplete callback measurement or logger failure; it is not itself network packet loss.'}
            communication['callback_log_vs_final_sim_counter']={'logged_records':len(self.commands),'final_sim_callback_count':self.sim.get('command_callbacks'),'equal':len(self.commands)==self.sim['command_callbacks'] if 'command_callbacks' in self.sim else None,'logger_error':self.sim.get('command_log_error')}
            matched_by_rx={row['received_at']:row for row in self.matches}
            sampled_apply=[];seen_applied=set()
            for row in physics:
                rx=row.get('applied_command_rx_at');apply=row.get('physics_apply_at')
                if rx is None or apply is None or rx in seen_applied or rx not in matched_by_rx:continue
                seen_applied.add(rx);matched=matched_by_rx[rx]
                if int(row.get('command_crc',-1))!=matched['crc']:continue
                sampled_apply.append({'callback_to_observed_apply':apply-rx,'send_to_observed_apply_upper':max(0.,apply-matched['call_before'])})
            communication['sampled_physics_application']={'observed_distinct_applied_commands':len(sampled_apply),'callback_to_first_observed_apply_ms':stats([row['callback_to_observed_apply'] for row in sampled_apply],scale=1e3),'send_to_first_observed_apply_upper_ms':stats([row['send_to_observed_apply_upper'] for row in sampled_apply],scale=1e3),'note':'Physics is logged every four5ms steps. The first observed application can follow an earlier unlogged step; these are observed hold/application ages and an upper bound, not exact first-actuation latency.'}
            metric['command_communication']=communication
        else:metric['command_communication']={'status':'UNAVAILABLE','reason':'per-callback command trace absent; sampled physics snapshots cannot count every callback','observed_local_send_records':len(sends),**sendmeta}
        observed=state_observations(self.timing,self.acycles)
        metric['state_communication']=match_states(self.publications,observed) if self.txstatus['available'] else {'status':'UNAVAILABLE','reason':'state publication trace absent; distinct sampled snapshots are not an all-callback count','distinct_observed_snapshots':len(observed)}
        native_sequences=[int(row['sequence']) for row in self.cycles if row.get('kind')=='input' and row.get('sequence') is not None]
        if native_sequences:metric['state_communication']['native_callback_counters_observed_by_control']={'first':native_sequences[0],'last':native_sequences[-1],'max':max(native_sequences),'distinct_sequences_observed':len(set(native_sequences)),'note':'Native sequence counts callbacks; gaps between50Hz control observations normally include unsampled200Hz callbacks and are not DDS packet loss.'}
        if self.asummary:metric['A_original_summary']=self.asummary
        return metric


def events_on(axes,run):
    colors={'INITIALIZING':'#e5bc55','ACTIVE':'#78b48b','HOLD':'#8fa8cc','PAUSED':'#8fa8cc','FAULT':'#df8b8b'}
    for ax in np.asarray(axes).reshape(-1):
        ax.grid(alpha=.22);ax.set_xlabel('Elapsed real time (s)')
        for row in run.metrics['phase_transitions']:
            at=row['elapsed'];ax.axvline(at,color=colors.get(row['to'],'gray'),alpha=.6,lw=.7)
        release=run.spec.get('release_at')
        if release is not None:ax.axvline(release,color='black',ls=':',lw=.8)


def plots(run,out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    generated=[]
    if run.physics:
        t=run.p_time;rpy=matrix(run.physics,'rpy',2)
        fig,axes=plt.subplots(4,2,figsize=(15,12),sharex=True)
        axes[0,0].plot(t,run.q[:,2],label='pelvis z');axes[0,0].set_ylabel('Height (m)')
        for i,name in enumerate(('roll','pitch')):axes[0,1].plot(t,rpy[:,i],label=name)
        axes[0,1].set_ylabel('Attitude (rad)');axes[0,1].legend()
        axes[1,0].plot(t,np.sqrt(np.mean(run.error**2,axis=1)),label='RMS29');axes[1,0].plot(t,np.max(np.abs(run.error),axis=1),label='max29',alpha=.7);axes[1,0].set_ylabel('Target minus actual (rad)');axes[1,0].legend()
        for i,side in enumerate(('left','right')):axes[1,1].plot(t,run.contact[:,i],label=side,alpha=.8)
        axes[1,1].set_ylabel('Foot geom contact force (N)');axes[1,1].legend()
        for axis in (0,3,6,9):axes[2,0].plot(t,run.q[:,7+axis],label=f'q{axis}',alpha=.8)
        axes[2,0].set_ylabel('Hip/knee actual (rad)');axes[2,0].legend(ncol=4)
        axes[2,1].plot(t,np.max(np.abs(matrix(run.physics,'pd_request',29)),axis=1),label='PD request');axes[2,1].plot(t,np.max(np.abs(matrix(run.physics,'actuator_force',29)),axis=1),label='actuator');axes[2,1].set_ylabel('Max torque (Nm)');axes[2,1].legend()
        axes[3,0].plot(t[1:],np.max(np.abs(np.diff(run.target,axis=0)),axis=1),label='received target step');axes[3,0].plot(t[1:],np.max(np.abs(np.diff(run.q[:,7:],axis=0)),axis=1),label='actual joint step');axes[3,0].set_ylabel('Sampled step (rad)');axes[3,0].legend()
        axes[3,1].plot(t,values(run.physics,'command_age_s')*1e3,label='recorded age (see schema)')
        axes[3,1].plot(t,[1e3*(r.get('physics_apply_at',r['time'])-r['applied_command_rx_at']) if r.get('applied_command_rx_at') else np.nan for r in run.physics],label='applied callback to observed apply');axes[3,1].set_ylabel('Command age (ms)');axes[3,1].legend()
        events_on(axes,run);fig.suptitle(f'{run.label}: real DDS physics (dotted line: fixture release; colored lines: control phase changes)');fig.tight_layout();path=out/f'{run.label}-motion.png';fig.savefig(path,dpi=145);plt.close(fig);generated.append(str(path))
        fig,ax=plt.subplots(figsize=(15,5));image=ax.imshow(run.error.T,aspect='auto',origin='lower',extent=[t[0],t[-1],-.5,28.5],cmap='coolwarm',vmin=-max(.1,np.nanpercentile(np.abs(run.error),99)),vmax=max(.1,np.nanpercentile(np.abs(run.error),99)));fig.colorbar(image,ax=ax,label='Target minus actual (rad)');ax.set(xlabel='Elapsed real time (s)',ylabel='Joint numeric index (unchanged29)',title=f'{run.label}: joint tracking');fig.tight_layout();path=out/f'{run.label}-joint-errors.png';fig.savefig(path,dpi=145);plt.close(fig);generated.append(str(path))
    if run.times:
        rows=run.times;actual=values(rows,'actual_start');t=actual-run.origin;complete=values(rows,'complete');planned=values(rows,'planned_release');fig,axes=plt.subplots(3,2,figsize=(15,10),sharex=True)
        axes[0,0].plot(t,(complete-actual)*1e3);axes[0,0].axhline(20,color='red',ls='--');axes[0,0].set_ylabel('Execution (ms)')
        axes[0,1].plot(t[1:],np.diff(actual)*1e3);axes[0,1].axhline(20,color='red',ls='--');axes[0,1].set_ylabel('Sampling interval (ms)')
        axes[1,0].plot(t,(actual-planned)*1e3);axes[1,0].set_ylabel('Wake delay (ms)')
        if run.pacer:
            axes[1,0].plot(values(run.pacer,'woke_at')-run.origin,(values(run.pacer,'woke_at')-values(run.pacer,'planned_release'))*1e3,label='actual wait return minus release',alpha=.7);axes[1,0].legend()
        axes[1,1].plot(t,(complete-planned-.02)*1e3);axes[1,1].axhline(0,color='red',ls='--');axes[1,1].set_ylabel('Planned deadline error (ms)')
        axes[2,0].plot(t,values(rows,'state_age_s')*1e3);axes[2,0].set_ylabel('Recorded feedback age (ms)')
        if run.matches:
            mt=[r['received_at']-run.origin for r in run.matches];axes[2,1].plot(mt,[r['fifo_upper_s']*1e3 for r in run.matches],label='FIFO upper');axes[2,1].plot(mt,[r['fifo_lower_s']*1e3 for r in run.matches],label='FIFO lower');axes[2,1].legend()
        axes[2,1].set_ylabel('Command callback latency bound (ms)');events_on(axes,run);fig.suptitle(f'{run.label}: strict20ms evidence (A planned releases unavailable)');fig.tight_layout();path=out/f'{run.label}-timing.png';fig.savefig(path,dpi=145);plt.close(fig);generated.append(str(path))
    return generated


def comparison(runs,out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(3,2,figsize=(15,10));anydata=False
    for run in runs:
        if run.physics:
            anydata=True;t=run.p_time
            axes[0,0].plot(t,run.q[:,2],label=run.label);axes[0,1].plot(t,np.sqrt(np.mean(run.error**2,axis=1)),label=run.label)
            axes[1,0].plot(t,run.q[:,7+3],label=run.label);axes[1,1].plot(t,np.linalg.norm(run.q[:,:2]-run.q[0,:2],axis=1),label=run.label)
        if run.times:
            actual=values(run.times,'actual_start');axes[2,0].plot(actual-run.origin,(values(run.times,'complete')-actual)*1e3,label=run.label);axes[2,1].plot(actual[1:]-run.origin,np.diff(actual)*1e3,label=run.label)
    if not anydata:plt.close(fig);return None
    for ax,label in zip(axes.reshape(-1),('Pelvis height (m)','Tracking RMS29 (rad)','Left knee actual (rad)','Horizontal displacement (m)','Execution duration (ms)','Sampling interval (ms)')):
        ax.set(xlabel='Elapsed real time (s)',ylabel=label);ax.grid(alpha=.2);ax.legend(fontsize=7)
    axes[2,0].axhline(20,color='red',ls='--');axes[2,1].axhline(20,color='red',ls='--');fig.suptitle('Recorded A/M physics and timing; fixtures must be compared separately');fig.tight_layout();path=out/'comparison.png';fig.savefig(path,dpi=150);plt.close(fig);return str(path)


def video(run,out,args):
    """Render recorded qpos with mj_forward only, without stepping or DDS."""
    os.environ.setdefault('MUJOCO_GL','egl')
    import mujoco
    import imageio.v2 as imageio
    from PIL import Image,ImageDraw
    frame_path=Path(run.spec.get('frames',run.path/'frames.npz'))
    with np.load(frame_path) as saved:
        times=np.asarray(saved['time']);qpos=np.asarray(saved['qpos'])
    if len(times)==0:raise ValueError('no saved physical frames')
    if args.scene:scene=Path(args.scene).resolve()
    else:
        import yaml
        shared=Path(args.shared).resolve();cfg=yaml.safe_load((shared/'sim2real/config/g1/g1_29dof_falcon.yaml').read_text());scene=(shared/'sim2real'/cfg['ROBOT_SCENE']).resolve()
    model=mujoco.MjModel.from_xml_path(str(scene));data=mujoco.MjData(model)
    if qpos.ndim!=2 or qpos.shape[1]!=model.nq:raise ValueError('saved qpos/model nq mismatch')
    renderer=mujoco.Renderer(model,height=args.height,width=args.width);camera=mujoco.MjvCamera();mujoco.mjv_defaultCamera(camera);camera.distance=2.5;camera.azimuth=135;camera.elevation=-15
    start=max(float(times[0]),args.video_start);end=min(float(times[-1]),args.video_end if args.video_end is not None else float(times[-1]))
    if end<=start:raise ValueError('video interval empty')
    path=out/f'{run.label}.mp4';count=0
    try:
        with imageio.get_writer(path,fps=args.fps,codec='libx264',quality=7,macro_block_size=16) as writer:
            for at in np.arange(start,end+1e-9,args.speed/args.fps):
                index=min(len(times)-1,max(0,int(np.searchsorted(times,at,side='right')-1)))
                data.qpos[:]=qpos[index];data.qvel[:]=0;mujoco.mj_forward(model,data)
                camera.lookat[:]=[data.qpos[0],data.qpos[1],max(.4,data.qpos[2])];renderer.update_scene(data,camera=camera)
                picture=Image.fromarray(renderer.render());draw=ImageDraw.Draw(picture);phase_index=np.searchsorted(run.time,at,side='right')-1;phase=run.phase[max(0,phase_index)] if run.phase else 'UNKNOWN'
                label=f'{run.label}  t={at:.2f}s  {phase}  z={data.qpos[2]:.3f}m\nOFFLINE RECORDED QPOS REPLAY / NO DDS / NO PHYSICS STEP'
                draw.rectangle((3,3,args.width-3,35),fill=(255,255,255));draw.text((7,6),label,fill=(0,0,0));writer.append_data(np.asarray(picture));count+=1
    finally:renderer.close()
    return {'path':str(path),'frames':count,'fps':args.fps,'speed':args.speed,'recorded_interval_s':[start,end],'source_frames':str(frame_path),'scene':str(scene),'scene_sha256':hashlib.sha256(scene.read_bytes()).hexdigest(),'method':'qpos replay + mj_forward only; no SDK, DDS or mj_step'}


def self_check():
    sends=[{'index':i,'before':i*.02,'after':i*.02+.001,'crc':7,'boundary':'synthetic unit probe'} for i in range(4)]
    result,rows=match_crc(sends,[{'received_at':i*.02+.0005,'crc':7,'count':i+1} for i in range(4)])
    assert result['matched']==4 and result['ambiguous_matches']==0
    assert all(r['fifo_lower_s']==0 for r in rows)
    delayed,_=match_crc(sends,[{'received_at':.061,'crc':7,'count':1}])
    assert delayed['ambiguous_matches']==1 and delayed['tx_without_observed_match']==3
    return {'status':'PASS','scope':'pure offline matching math only; synthetic inputs are not deployment evidence'}


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('paths',nargs='*',type=Path);parser.add_argument('--out',required=True,type=Path);parser.add_argument('--no-plots',action='store_true');parser.add_argument('--video',action='store_true');parser.add_argument('--scene',type=Path);parser.add_argument('--shared',default='/home/ivy/robotics/FALCON-deploy');parser.add_argument('--fps',type=float,default=25);parser.add_argument('--speed',type=float,default=1);parser.add_argument('--video-start',type=float,default=0);parser.add_argument('--video-end',type=float);parser.add_argument('--width',type=int,default=960);parser.add_argument('--height',type=int,default=640);parser.add_argument('--self-check',action='store_true');args=parser.parse_args()
    args.out.mkdir(parents=True,exist_ok=True)
    if args.self_check:dump(args.out/'matching-self-check.json',self_check())
    runs=[];allmetrics=[]
    for path in args.paths:
        try:
            run=Run(path,args.shared);run.metrics['artifacts']={'plots':plots(run,args.out) if not args.no_plots else []}
            if args.video:
                try:run.metrics['artifacts']['video']=video(run,args.out,args)
                except Exception:run.metrics['artifacts']['video_error']=traceback.format_exc()
            dump(args.out/f'{run.label}-metrics.json',run.metrics);allmetrics.append(run.metrics);runs.append(run)
            print(json.dumps({'run':run.label,'variant':run.variant,'physics_rows':len(run.physics),'control_rows':len(run.ctrl),'error':run.sim.get('error'),'metrics':str(args.out/f'{run.label}-metrics.json')}),flush=True)
        except Exception:
            failure={'path':str(path),'analysis_error':traceback.format_exc()};allmetrics.append(failure);print(json.dumps(failure),file=sys.stderr)
    combined={'tool_sha256':hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),'runs':allmetrics,'offline_only':True,'missing_trace_never_implies_packet_loss':True}
    if len(runs)>1 and not args.no_plots:combined['comparison_plot']=comparison(runs,args.out)
    dump(args.out/'analysis.json',combined)
    return 1 if any('analysis_error' in r for r in allmetrics) else 0


if __name__=='__main__':raise SystemExit(main())
