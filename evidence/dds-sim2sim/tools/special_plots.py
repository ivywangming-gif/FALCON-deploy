#!/usr/bin/env python3
"""Offline special-input A/M figure and M600 run/closure timing separation.

Reads recorded JSONL only. No deployment imports, SDK, DDS or physics stepping.
Do not invoke while the serial timing experiments are running.
"""
from __future__ import annotations
import argparse
from collections import Counter
import json
import math
from pathlib import Path

import numpy as np

ROOT=Path('/home/ivy/robotics/FALCON-deploy')
JOINTS=[('Knees (rad)',[(3,'L knee'),(9,'R knee')]),
        ('Ankle pitch (rad)',[(4,'L ankle pitch'),(10,'R ankle pitch')]),
        ('Shoulder pitch / elbow (rad)',[(15,'L shoulder pitch'),(18,'L elbow'),(22,'R shoulder pitch'),(25,'R elbow')]),
        ('Wrist pitch (rad)',[(20,'L wrist pitch'),(27,'R wrist pitch')])]


def read_json(path,default=None):
    try:return json.loads(Path(path).read_text())
    except (OSError,ValueError):return default


def rows(path,kind=None):
    selected=[];invalid=0
    if not Path(path).is_file():return selected,{'available':False,'path':str(path),'invalid_lines':0}
    counts=Counter()
    for line in Path(path).open():
        try:r=json.loads(line)
        except ValueError:invalid+=1;continue
        counts[r.get('kind','unlabelled')]+=1
        if kind is None or r.get('kind')==kind:selected.append(r)
    return selected,{'available':True,'path':str(path),'invalid_lines':invalid,'kinds':dict(counts),'selected_records':len(selected)}


def plain(value):
    if isinstance(value,dict):return {str(k):plain(v) for k,v in value.items()}
    if isinstance(value,(list,tuple)):return [plain(v) for v in value]
    if isinstance(value,np.ndarray):return plain(value.tolist())
    if isinstance(value,np.generic):return plain(value.item())
    if isinstance(value,float) and not math.isfinite(value):return None
    return value


def stats(values):
    a=np.asarray(values,dtype=float);a=a[np.isfinite(a)]
    if not len(a):return {'n':0}
    return {'n':len(a),'min':float(a.min()),'mean':float(a.mean()),'p50':float(np.percentile(a,50)),'p95':float(np.percentile(a,95)),'p99':float(np.percentile(a,99)),'max':float(a.max())}


def number(value,default=np.nan):
    try:return float(value) if value is not None else default
    except (TypeError,ValueError):return default


def fixture(path):
    spec=read_json(path/'spec.json',{});physics,status=rows(path/'physics.jsonl','physics');events=read_json(path/'inputs.json',[])
    if isinstance(events,dict):events=events.get('events',[])
    physics=[r for r in physics if 0<=r.get('elapsed',-1)<=38]
    return {'path':path,'spec':spec,'physics':physics,'status':status,'events':events}


def special_figure(a,m,out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(6,2,figsize=(19,20),sharex=True,squeeze=False)
    figure_stats={}
    for column,(label,run) in enumerate((('A original',a),('M candidate',m))):
        physics=run['physics'];spec=run['spec'];events=run['events']
        t=np.asarray([r['elapsed'] for r in physics]);q=np.asarray([r['qpos'][7:] for r in physics]);target=np.asarray([r['target'] for r in physics])
        pause=[r['at'] for r in events if r.get('kind')=='pause']
        height_events=sorted([r for r in events if r.get('kind')=='height'],key=lambda r:r['at'])
        # This dashed line is the shared requested script, including times after
        # an A fall. It is explicitly not evidence that a stopped A executed it.
        ct=[0.];cv=[.75]
        for event in height_events:ct.append(event['at']);cv.append(float(event['value']))
        ct.append(38.);cv.append(cv[-1])
        axes[0,column].step(ct,cv,where='post',color='black',ls='--',lw=1.3,label='Shared requested height')
        if len(physics):
            height=np.asarray([r['height'] for r in physics]);rpy=np.asarray([r['rpy'] for r in physics])
            axes[0,column].plot(t,height,color='#2862a3',lw=1.2,label='Actual pelvis z')
            axes[1,column].plot(t,rpy[:,0],label='Roll',color='#2862a3');axes[1,column].plot(t,rpy[:,1],label='Pitch',color='#dc7b2e')
            for row,(ylabel,group) in enumerate(JOINTS,start=2):
                colors=['#2862a3','#249a76','#dc7b2e','#ab4e77'] if len(group)==4 else ['#2862a3','#dc7b2e']
                for (axis,name),color in zip(group,colors):
                    axes[row,column].plot(t,target[:,axis],color=color,ls='--',lw=.95,label=name+' target')
                    axes[row,column].plot(t,q[:,axis],color=color,lw=1.1,label=name+' actual')
            figure_stats[label]={'physical_samples_0_to_38':len(physics),'last_physical_elapsed_s':float(t[-1]),'height_m':stats(height),'fixture':{k:spec.get(k) for k in ('initial','support','release_at')},'joint_peaks':{name:{'axis':axis,'received_applied_target_rad':stats(target[:,axis]),'actual_rad':stats(q[:,axis])} for _,group in JOINTS for axis,name in group}}
        else:figure_stats[label]={'physical_samples_0_to_38':0,'trace':run['status']}
        release=spec.get('release_at')
        for row in range(6):
            ax=axes[row,column];ax.set_xlim(0,38);ax.grid(alpha=.22);ax.tick_params(labelbottom=True)
            if release is not None:ax.axvline(release,color='black',ls=':',lw=1.,label='Fixture release' if row==0 else None)
            for at in pause:ax.axvline(at,color='#a53333',ls='-.',lw=.95,label='Pause request' if row==0 else None)
            ax.set_ylabel((['Height (m)','Base attitude (rad)']+[r[0] for r in JOINTS])[row])
            ax.set_xlabel('Elapsed real time (s)')
            ax.legend(loc='best',fontsize=7,ncol=2 if row!=4 else 2,framealpha=.85)
        last=f'{t[-1]:.3f}s' if len(t) else 'unavailable'
        axes[0,column].set_title(f'{label}: initial={spec.get("initial")}  support={spec.get("support")}\nrelease={release}s; physical trace ends at {last}',fontsize=12)
    # Match y ranges across the A/M columns so their scale cannot disguise peaks.
    for row in range(6):
        limits=[ax.get_ylim() for ax in axes[row]];lo=min(v[0] for v in limits);hi=max(v[1] for v in limits)
        for ax in axes[row]:ax.set_ylim(lo,hi)
    fig.suptitle('Same special-input script, real DDS + MuJoCo recorded physics\nActual/received-target traces end where recording ends; requested-height schedule continues as reference only',fontsize=15)
    fig.tight_layout(rect=[0,.025,1,.96]);fig.text(.5,.008,'Shared requests: height .70 at14s / .75 at18s; waist .1 at22s / zero at25s; hands x +.01 at27s / back at30s; pause at34s. Simulation peaks do not establish a unique real-hardware cause.',ha='center',fontsize=9)
    image=out/'A-M-special-comparison.png';fig.savefig(image,dpi=155);plt.close(fig)
    return {'plot':str(image),'runs':figure_stats,'interpretation':'Knee/arm target and actual extrema with input timing only; no unique causal diagnosis of real-robot squat or arm swing.'}


def partition_stats(physics):
    ages=np.asarray([number(r.get('command_age_s'))*1e3 for r in physics])
    clipped=[];steps=[];gaps=[]
    for row in physics:
        requested=np.asarray(row.get('pd_request',[]),dtype=float);ctrl=np.asarray(row.get('ctrl',[]),dtype=float)
        if requested.shape==ctrl.shape and requested.size:clipped.append(bool(np.any(np.abs(requested-ctrl)>1e-7)))
    for previous,current in zip(physics,physics[1:]):
        if len(previous.get('target',[]))!=29 or len(current.get('target',[]))!=29:continue
        steps.append(float(np.max(np.abs(np.asarray(current['target'])-previous['target']))))
        gaps.append(int(current.get('command_count',0))-int(previous.get('command_count',0)))
    peak=None
    if steps:
        index=int(np.argmax(steps));peak={'sampled_step_rad':steps[index],'from_elapsed':physics[index]['elapsed'],'to_elapsed':physics[index+1]['elapsed'],'callback_count_change_between_samples':gaps[index]}
    return {'sampled_physics_rows':len(physics),'elapsed_span_s':[physics[0]['elapsed'],physics[-1]['elapsed']] if physics else None,'recorded_applied_command_age_ms':stats(ages),'sampled_pd_clip_rows':int(sum(clipped)),'sampled_pd_clip_fraction':float(np.mean(clipped)) if clipped else None,'physics_sampled_target_step_rad':stats(steps),'largest_physics_sampled_target_step':peak,'sample_intervals_spanning_multiple_command_callbacks':sum(gap>1 for gap in gaps),'note':'Physics is sampled every four5ms steps. A target difference can aggregate multiple received commands; it is not a per-SDK-send step. Clip counts here cover only sampled rows.'}


def m600_stats(path):
    spec=read_json(path/'spec.json',{});sim=read_json(path/'sim.json',{});physics,pstatus=rows(path/'physics.jsonl','physics')
    active=[r for r in physics if 0<=r.get('elapsed',-1)<=600.]
    closure=[r for r in physics if r.get('elapsed',-1)>600.]
    controls,cstatus=rows(path/'M-control.jsonl','cycle')
    try:origin=float((path/'control-start').read_text())
    except (OSError,ValueError):origin=0.
    normal_controls=[r for r in controls if origin<=r.get('time',-1)<=origin+600.]
    control_steps=[];control_peak=None
    for previous,current in zip(normal_controls,normal_controls[1:]):
        if len(previous.get('target',[]))!=29 or len(current.get('target',[]))!=29:continue
        step=float(np.max(np.abs(np.asarray(current['target'])-previous['target'])))
        control_steps.append(step)
        if control_peak is None or step>control_peak['step_rad']:control_peak={'step_rad':step,'from_elapsed':previous['time']-origin,'to_elapsed':current['time']-origin,'phase':current.get('phase')}
    peak=max((r for r in physics if math.isfinite(number(r.get('command_age_s')))),key=lambda r:number(r.get('command_age_s')),default=None)
    last_accepted_send=None
    timing,tstatus=rows(path/'timing.jsonl','timing')
    for row in timing:
        receipt=row.get('receipt');window=row.get('send_times')
        if isinstance(receipt,dict) and receipt.get('accepted') and window and window.get('sdk_call_after') is not None:
            at=window['sdk_call_after']-origin
            if last_accepted_send is None or at>last_accepted_send:last_accepted_send=at
    return {'path':str(path),'requested_seconds':spec.get('seconds'),'normal_partition_rule':'0 <= elapsed <=600 seconds exactly','closure_partition_rule':'elapsed >600 seconds; simulator bridge can retain the last received PD command after the controller stops','normal_0_to_600':partition_stats(active),'extra_simulator_closure_tail':partition_stats(closure),
            'global_peak_age':{'elapsed':peak['elapsed'],'age_ms':peak.get('command_age_s',np.nan)*1e3,'belongs_to_closure_tail':peak['elapsed']>600.,'applied_command_rx_at':peak.get('applied_command_rx_at'),'physics_apply_at':peak.get('physics_apply_at')} if peak else None,
            'last_recorded_accepted_sdk_send_elapsed_s':last_accepted_send,'normal_control_cycle_target_step_rad':stats(control_steps),'normal_control_largest_target_step':control_peak,'control_step_definition':'Consecutive successful control-cycle target records, representing each accepted local send in this chain. Kept separate from downsampled physics target differences; no receiver ACK is inferred.',
            'full_sim_clip_step_count_including_closure':sim.get('torque_clip_steps'),'full_sim_physics_steps_including_closure':sim.get('physics_steps'),'trace_availability':{'physics':pstatus,'control_cycles':cstatus,'timing':tstatus},
            'interpretation':'A global age near199ms in the extra closure tail is residual bridge-held PD after control stopped. It must not be reported as normal running command latency. Retained PD during closure is a simulator shutdown behavior requiring its own explanation, not a relaxation of the20ms run standard.'}


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--a',type=Path,default=ROOT/'evidence/dds-sim2sim/A-special-001');parser.add_argument('--m',type=Path,default=ROOT/'evidence/dds-sim2sim/M-special-001');parser.add_argument('--m600',type=Path);parser.add_argument('--out',required=True,type=Path);parser.add_argument('--stats-only',action='store_true');args=parser.parse_args();args.out.mkdir(parents=True,exist_ok=True)
    result={'offline_only':True,'strict_600s_boundary_retained':True}
    if not args.stats_only:result['special_comparison']=special_figure(fixture(args.a),fixture(args.m),args.out)
    if args.m600:result['M600']=m600_stats(args.m600)
    (args.out/'special-and-M600-metrics.json').write_text(json.dumps(plain(result),indent=2,allow_nan=False)+'\n')
    print(json.dumps({'output':str(args.out),'plot':result.get('special_comparison',{}).get('plot'),'has_M600':'M600' in result}))


if __name__=='__main__':main()
