#!/usr/bin/env python3
"""Compact offline remote-loss windows from saved real-DDS physical trajectories.

No DDS/controller/Policy/SDK imports and no simulation integration. Values are
descriptive; this tool deliberately defines no new hardware or gait threshold.
"""
from __future__ import annotations
import argparse
import hashlib
import importlib.util
import json
from pathlib import Path
import sys
import numpy as np

ROOT=Path(__file__).resolve().parents[3]
HELPER=ROOT/'evidence/final-remote-validation/tools/analyze.py'
spec=importlib.util.spec_from_file_location('frozen_remote_analysis',HELPER)
analysis=importlib.util.module_from_spec(spec);sys.modules[spec.name]=analysis;spec.loader.exec_module(analysis)
stats=analysis.stats


def read_rows(path):return list(analysis.records(path))


def window(run,lo,hi):
    mask=(run.pt>=lo)&(run.pt<hi)
    n=int(mask.sum())
    return dict(requested_wall_s=[lo,hi],observed_samples=n,
        observed_wall_span_s=run.pt[mask][[0,-1]].tolist() if n else None,
        requested_boundaries_covered=bool(n and run.pt[0]<=lo and run.pt[-1]>=hi),
        base_height_m=stats(run.qpos[mask,2]),roll_rad=stats(run.rpy[mask,0]),pitch_rad=stats(run.rpy[mask,1]),
        actual_velocity={k:stats(run.actual_velocity[mask,i]) for i,k in enumerate(analysis.AXES)},
        recorded_semantic_target={k:stats(run.observed_velocity[mask,i]) for i,k in enumerate(analysis.AXES)},
        observed_stand_values=np.unique(run.observed_stand[mask]).tolist(),
        support_samples=int(np.sum(run.support[mask])),controller_stopped_samples=int(np.sum(run.stopped[mask])),
        displacement_world_xy_m=(run.qpos[mask,:2][-1]-run.qpos[mask,:2][0]).tolist() if n else None,
        path_world_xy_m=float(np.linalg.norm(np.diff(run.qpos[mask,:2],axis=0),axis=1).sum()) if n else None,
        heading_change_rad=float(run.heading[mask][-1]-run.heading[mask][0]) if n else None,
        foot_geom_contact_force_N={s:stats(run.contact[mask,i]) for i,s in enumerate(['left','right'])},
        note='All logged physical samples retained, including post-controller-stop. Semantic targets use latest completed control sample; not a per-packet application identity.')


def compact(run):
    timing=read_rows(run.path/'timing.jsonl')
    timing=[r for r in timing if r.get('kind')=='timing']
    transitions=[];previous=None
    for r in timing:
        signature=tuple(r.get(k) for k in ['phase','remote_latched','remote_recovery_pending','input_armed','control_confirmed','transport_revoked','reason'])
        if signature!=previous:
            transitions.append(dict(elapsed_s=r['actual_start']-run.origin,**{k:r.get(k) for k in ['phase','remote_latched','remote_recovery_pending','input_armed','control_confirmed','transport_revoked','reason','transport_reason','remote_age_s','lin_vel_command','ang_vel_command','stand_command','snapshot_tick','state_age_s','receipt']}))
            previous=signature
    callbacks=read_rows(run.path/'commands-rx.jsonl')
    callbacks=[r for r in callbacks if r.get('kind')=='command_received']
    inputs=read_rows(run.path/'M-control.jsonl')
    events=[r for r in inputs if r.get('kind') not in ['cycle','input','raw_input']]
    post=run.stopped
    return dict(run=run.path.name,path=str(run.path),summary=run.result,
        exact_pair_counts=dict(run.pairing),physical_samples=len(run.pt),physics_clock_ratio=(run.simt[-1]-run.simt[0])/(run.pt[-1]-run.pt[0]),
        windows={label:window(run,lo,hi) for label,lo,hi in [('before_loss',16,19),('initial_response',19,21),('disconnected_settled',21,24),('stale_reconnect',24,26),('neutral_without_start',26,27),('nonneutral_start_rejected',27,27.2),('neutral_before_authorization',28,29),('authorized_stance',29.2,31),('new_motion',32.5,36),('final_stance',37.7,40)]},
        whole_unsupported=dict(height_m=stats(run.qpos[~run.support,2]),roll_rad=stats(run.rpy[~run.support,0]),pitch_rad=stats(run.rpy[~run.support,1])),
        timing=run.timing_metrics(),control_transitions=transitions,controller_events=events,
        command_callbacks=len(callbacks),post_controller_stop=dict(samples=int(post.sum()),command_count=stats([r.get('command_count') for r,m in zip(run.p,post) if m]),
            note='No new callback after exit is not proof that a still-running controller rejects rearm.'),
        limits=['Local receive age is not end-to-end/source age.','Physical sample rate is50Hz; not all200Hz extrema.',
            'Foot-geom loads are original bridge records, not independently classified ground-only forces.',
            'Completed windows/physical response do not qualify real hardware or remove STRICT TIMING NOT_MET.'])


def plot(run,out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axs=plt.subplots(6,1,figsize=(14,15),sharex=True)
    colors=['#008cc1','#e48625','#257747']
    for i,k in enumerate(analysis.AXES):
        axs[i].plot(run.pt,run.actual_velocity[:,i],color=colors[i],lw=.8,label='actual '+k)
        axs[i].plot(run.pt,run.observed_velocity[:,i],color='#222222',lw=1,label='observed semantic target')
        axs[i].legend(loc='upper right');axs[i].set_ylabel(k)
    axs[3].plot(run.pt,run.qpos[:,2],label='base height m')
    axs[3].plot(run.pt,run.rpy[:,0],label='roll rad');axs[3].plot(run.pt,run.rpy[:,1],label='pitch rad');axs[3].legend(loc='upper right')
    axs[4].plot(run.pt,run.contact[:,0],label='left foot-geom force N',lw=.7)
    axs[4].plot(run.pt,run.contact[:,1],label='right foot-geom force N',lw=.7);axs[4].legend(loc='upper right')
    timing=[r for r in read_rows(run.path/'timing.jsonl') if r.get('kind')=='timing']
    t=np.asarray([r['actual_start']-run.origin for r in timing])
    axs[5].plot(t,[r.get('remote_age_s',np.nan) if r.get('remote_age_s') is not None else np.nan for r in timing],label='remote RX age s')
    axs[5].step(t,[float(r.get('remote_latched')) if isinstance(r.get('remote_latched'),bool) else np.nan for r in timing],where='post',label='remote latch0/1')
    axs[5].step(run.pt,run.stopped.astype(float),where='post',label='controller stopped0/1')
    axs[5].legend(loc='upper right');axs[5].set_xlabel('Experiment wall elapsed s')
    for ax in axs:
        for at in [19,24,26,27,29,31,32,36,37]:ax.axvline(at,color='.75',lw=.5)
        ax.grid(alpha=.2)
    fig.suptitle(run.path.name+' — recorded physical response; no new acceptance thresholds')
    fig.tight_layout();fig.savefig(out/'response.png',dpi=130);plt.close(fig)


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('runs',nargs='+',type=Path)
    p.add_argument('--out',type=Path,required=True);p.add_argument('--no-plots',action='store_true');a=p.parse_args()
    if a.out.exists():p.error('output exists')
    if len({x.name for x in a.runs})!=len(a.runs):p.error('run names must be unique')
    a.out.mkdir(parents=True,exist_ok=False);summaries=[]
    for path in a.runs:
        run=analysis.Run(path);out=a.out/path.name;out.mkdir();r=compact(run)
        analysis.write_json(out/'metrics.json',r);summaries.append(r)
        if not a.no_plots:plot(run,out)
        print(path.name,len(run.p),'physics samples',flush=True)
    analysis.write_json(a.out/'summary.json',dict(method='Offline saved JSONL arithmetic, no controller or physics run',runs=summaries))
    paths=[p.resolve() for p in a.runs]
    files=[p/n for p in paths for n in ['spec.json','summary.json','sim.json','physics.jsonl','M-control.jsonl','timing.jsonl','commands-rx.jsonl','remote-tx.jsonl','control-start'] if (p/n).exists()]
    files += [Path(__file__),HELPER]
    analysis.write_json(a.out/'manifest.json',dict(sources_sha256={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in files}))
    return 0

if __name__=='__main__':raise SystemExit(main())
