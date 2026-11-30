#!/usr/bin/env python3
"""Offline recorded comparison of frozen and candidate M remote-loss behavior.

Reuse the frozen renderer's qpos/telemetry/scene helpers; never import control,
SDK, DDS or Policy, and never call mj_step. Both sides read actual M telemetry.
"""
from __future__ import annotations
import argparse
from dataclasses import replace
import importlib.util
import json
import math
from pathlib import Path
import shutil
import subprocess

ROOT=Path(__file__).resolve().parents[3]
HELPER=ROOT/'evidence/final-remote-validation/tools/render.py'
spec=importlib.util.spec_from_file_location('frozen_falcon_renderer',HELPER)
renderer=importlib.util.module_from_spec(spec)
import sys
sys.modules[spec.name]=renderer
spec.loader.exec_module(renderer)


class Run(renderer.Run):
    def __init__(self,path):
        super().__init__(path,'M')
        control=renderer.trace(self.path/'timing.jsonl',{'actual_start','phase','remote','input_armed',
            'lin_vel_command','ang_vel_command','stand_command','remote_latched','remote_recovery_pending',
            'remote_age_s','reason','control_confirmed','transport_revoked','transport_reason'}, {'timing'})
        for row in control:
            row['elapsed']=row['actual_start']-self.start
            if row.get('remote_age_s') is None and isinstance(row.get('remote'),dict):
                received=row['remote'].get('received_at')
                if isinstance(received,(int,float)):row['remote_age_s']=row['actual_start']-received
        self.control,self.control_times=renderer.timed(control,'elapsed')
        events=renderer.trace(self.path/'M-control.jsonl',{'kind','time','reason'}, {'fault','remote_lost','remote_rearmed'})
        for row in events:row['elapsed']=row['time']-self.start
        self.events,self.event_times=renderer.timed(events,'elapsed')

    def sample(self,elapsed):
        s=super().sample(elapsed)
        event=renderer.latest(self.phases,self.phase_times,min(elapsed,self.end))
        c=dict(s.control)
        if event.get('kind')=='fault':c['reason']=event.get('reason','')
        lifecycle=renderer.latest(self.events,self.event_times,min(elapsed,self.end))
        if lifecycle:c['remote_event']=lifecycle['kind']+(' '+lifecycle['reason'] if lifecycle.get('reason') else '')
        return replace(s,control=c)


class Artwork(renderer.Artwork):
    def compose(self,elapsed,mode,panels,**kwargs):
        from PIL import Image,ImageDraw
        image=Image.fromarray(super().compose(elapsed,mode,panels,**kwargs))
        draw=ImageDraw.Draw(image)
        draw.rectangle((0,0,650,45),fill=(8,15,26))
        self.fit(draw,'FALCON REMOTE DISCONNECT',24,11,620,(241,246,255),self.bold)
        for x,_,run,s,title,accent in panels:
            c=s.control;latched=c.get('remote_latched');age=c.get('remote_age_s')
            age_text='n/a' if age is None else f'{age*1000:.1f}ms'
            latch_text='n/a' if latched is None else str(latched)
            draw.rectangle((x,renderer.VIEW_TOP,x+960,renderer.VIEW_TOP+64),fill=(30,42,59))
            sample_at=c.get('elapsed')
            sample_text='n/a' if sample_at is None else f'{sample_at:.3f}s'
            self.fit(draw,f"Last control @{sample_text}: RX age {age_text} | latch {latch_text} | neutral armed {c.get('input_armed','n/a')}",
                x+24,renderer.VIEW_TOP+5,912,(250,229,181),self.small)
            reason=c.get('reason') or c.get('transport_reason') or c.get('remote_event') or 'no controller fault'
            self.fit(draw,f"Event: {reason} | authority {c.get('control_confirmed','n/a')}",
                x+24,renderer.VIEW_TOP+33,912,(255,182,145),self.small)
        return renderer.np.asarray(image)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--baseline',type=Path,required=True)
    p.add_argument('--candidate',type=Path,required=True)
    p.add_argument('--out',type=Path,required=True,help='New output directory; refuses overwrite')
    p.add_argument('--check-only',action='store_true')
    a=p.parse_args()
    if a.out.exists():p.error('output already exists')
    old,new=Run(a.baseline),Run(a.candidate)
    scene_path=ROOT/'humanoidverse/data/robots/g1/scene_g1_29dof_freebase.xml'
    count=math.ceil(max(old.end,new.end)*renderer.FPS)+1
    manifest=dict(method='Latest actual saved qpos plus mj_forward only; no integration or interpolation',
        baseline=old.provenance(),candidate=new.provenance(),scene=str(scene_path),scene_sha256=renderer.digest(scene_path),
        renderer_source_sha256=renderer.digest(Path(__file__)),helper_source=str(HELPER),helper_sha256=renderer.digest(HELPER),
        width=1920,height=1080,fps=30,speed=1,frames=count,duration_s=count/30,
        velocity_method='Recorded free-base world linear qvel rotated into horizontal heading; heading derivative against recorded wall elapsed',
        remote_method='Raw transmitted publication and controller-received telemetry; no schedule-derived command substitution',
        fault_method='Actual M fault/cycle/timing records. Frozen earlier endpoint visibly held, no fabricated continued physics.',
        check_only=a.check_only,videos=[])
    a.out.mkdir(parents=True,exist_ok=False)
    (a.out/'input-manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
    if a.check_only:return 0
    if not shutil.which('ffmpeg'):raise RuntimeError('ffmpeg unavailable')
    scene=renderer.Scene(scene_path);art=Artwork()
    video=a.out.resolve()/'FALCON_REMOTE_DISCONNECT_COMPARISON.mp4'
    command=['ffmpeg','-nostdin','-hide_banner','-loglevel','warning','-n','-f','rawvideo','-pixel_format','rgb24',
        '-video_size','1920x1080','-framerate','30','-i','pipe:0','-an','-c:v','libx264','-preset','veryfast',
        '-crf','19','-pix_fmt','yuv420p','-movflags','+faststart',str(video)]
    try:
        with video.with_suffix('.ffmpeg.log').open('x') as log:
            proc=subprocess.Popen(command,stdin=subprocess.PIPE,stdout=log,stderr=subprocess.STDOUT)
            try:
                for i in range(count):
                    t=i/30;o,n=old.sample(t),new.sample(t)
                    panels=[(0,scene.picture(o,'front'),old,o,'FROZEN 7dcb8c6 / OLD HANDLER',(242,183,120)),
                        (960,scene.picture(n,'front'),new,n,'CANDIDATE / PAUSE ON REMOTE LOSS',(111,211,234))]
                    proc.stdin.write(art.compose(t,'comparison',panels).tobytes())
                    if i%300==0:print(json.dumps(dict(frame=i,frames=count,elapsed=t)),flush=True)
                proc.stdin.close()
                if proc.wait()!=0:raise RuntimeError('ffmpeg failed; see log')
            except BaseException:
                if proc.stdin and not proc.stdin.closed:proc.stdin.close()
                if proc.poll() is None:proc.terminate();proc.wait()
                raise
    finally:scene.close()
    manifest['videos']=[dict(path=str(video),sha256=renderer.digest(video),frames=count,duration_s=count/30,width=1920,height=1080,fps=30,speed=1)]
    (a.out/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
    print(json.dumps(dict(render='COMPLETE',video=str(video))),flush=True)
    return 0

if __name__=='__main__':raise SystemExit(main())
