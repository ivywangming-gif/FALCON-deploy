#!/usr/bin/env python3
"""Isolated experiment adapter: original MuJoCo PD/HG bridge -> real DDS -> A/M.

No real-mode entry, SDK replacement or in-memory command path. All commands used
by physics come from the original SDK subscriber. Original legacy entry guards
stay closed. Headless construction/topic remap are limited to this experiment.
"""
from __future__ import annotations
import argparse
import copy
from collections import deque
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import time
import traceback
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path: sys.path.insert(0, str(ROOT))
OUT = ROOT / 'evidence/dds-sim2sim'
TOPICS = {'rt/lowcmd':'rt/falcon_round2/lowcmd','rt/lowstate':'rt/falcon_round2/lowstate','rt/wirelesscontroller':'rt/falcon_round2/wirelesscontroller'}


def isolated():
    if sorted(n for _, n in socket.if_nameindex()) != ['lo']:
        raise RuntimeError('private network namespace with only lo required')


def write(path, value):
    with Path(path).open('x') as f: json.dump(value, f, indent=2, allow_nan=False)


def load_original(module, relative):
    path = ROOT.parent / 'FALCON-original' / relative
    spec = importlib.util.spec_from_file_location(module, path)
    obj = importlib.util.module_from_spec(spec); spec.loader.exec_module(obj)
    return obj


def configure_sdk():
    from sim2real.minimal.protocol import initialize_loopback
    initialize_loopback()
    import unitree_sdk2py.core.channel as ch
    # Actual original SDK objects, only topic strings replaced before creation.
    pub, sub = ch.ChannelPublisher, ch.ChannelSubscriber
    ch.ChannelPublisher = lambda name, cls: pub(TOPICS.get(name,name), cls)
    ch.ChannelSubscriber = lambda name, cls: sub(TOPICS.get(name,name), cls)


def scenario(name):
    rows=[dict(at=.02,kind='initialize'),dict(at=11.1,kind='policy')]
    if name=='entry': return rows
    if name=='special':
        return rows+[dict(at=14,kind='height',value=.70),dict(at=18,kind='height',value=.75),dict(at=22,kind='waist',value=[.1,0,0]),dict(at=25,kind='waist',value=[0,0,0]),dict(at=27,kind='hand_delta',value=[.01,0,0]),dict(at=30,kind='hand_delta',value=[-.01,0,0]),dict(at=34,kind='pause')] 
    # Same semantic values for A/M. No online PD/action changes.
    rows += [dict(at=14,kind='stand',value=True),dict(at=14.2,kind='velocity',value=[.1,0,0]),
             dict(at=18,kind='velocity',value=[-.1,0,0]),dict(at=22,kind='velocity',value=[0,.1,0]),
             dict(at=26,kind='velocity',value=[0,0,.1]),dict(at=30,kind='pause'),
             dict(at=33,kind='stand',value=False),dict(at=34,kind='height',value=.70),
             dict(at=38,kind='height',value=.75),dict(at=42,kind='waist',value=[.1,0,0]),
             dict(at=45,kind='waist',value=[0,0,0]),dict(at=47,kind='hand_delta',value=[.01,0,0]),
             dict(at=50,kind='hand_delta',value=[-.01,0,0])]
    # After专项 first minute, repeat trained small motions with normal stops.
    for start in range(56,590,16):
        rows += [dict(at=start,kind='stand',value=True),dict(at=start+.02,kind='velocity',value=[.1,0,0]),
                 dict(at=start+4,kind='velocity',value=[0,-.1,0]),dict(at=start+8,kind='velocity',value=[0,0,-.1]),
                 dict(at=start+12,kind='pause')]
    return sorted(rows,key=lambda r:r['at'])


def remote_scenario(name):
    """Raw DDS values only. Coordinates match original joystick processing.

    Each row holds until the next. No Engine fields are written by this source.
    Policy commands shown in metadata are expectations, never injected values.
    """
    def row(at,label,keys=0,lx=0.,ly=0.,rx=0.,ry=0.,enabled=True):
        return dict(at=at,label=label,keys=keys,axes=[lx,ly,rx,ry],enabled=enabled)
    rows=[row(0,'neutral'),row(.2,'initialize A+X',1280),row(.4,'neutral'),
          row(11.1,'policy START',4),row(11.3,'static standing; height 0.75m')]
    if name=='basic':
        return rows+[
            row(43,'walk toggle R2',16),row(43.2,'zero velocity; walking mode'),
            row(45,'forward small',ly=.2),row(49,'forward representative',ly=.5),
            row(55,'backward',ly=-.4),row(61,'stick neutral'),
            row(63,'left translation',lx=-.3),row(69,'right translation',lx=.3),
            row(75,'left yaw',rx=-.4),row(81,'right yaw',rx=.4),
            row(87,'forward + yaw',ly=.4,rx=-.3),
            row(95,'forward + lateral',ly=.4,lx=-.25),
            row(103,'vx + vy + yaw',ly=.35,lx=.25,rx=.3),
            row(111,'direction reversal 3D',ly=-.25,lx=-.2,rx=-.25),
            row(119,'stick neutral; walking mode'),
            row(124,'stance toggle R2',16),row(124.2,'stable stance'),
            row(130,'walk toggle R2',16),row(130.2,'zero velocity; walking mode'),
            row(131,'restart forward',ly=.3),row(135,'stick neutral'),
            row(137,'stance toggle R2',16),row(137.2,'final stable stance')]
    if name=='entry':return rows
    if name=='nonneutral':
        return [row(0,'nonneutral startup',ly=.5),row(.2,'nonneutral init request',1280,ly=.5),
                row(.5,'nonneutral startup',ly=.5),row(2,'neutral unlock'),
                row(2.3,'initialize after neutral',1280),row(2.5,'neutral'),
                row(13.5,'policy START',4),row(13.7,'static stance')]
    if name=='held':
        return rows+[row(14,'hold R2 for 1s',16),row(15,'neutral'),
            row(16,'conflict START+A (unknown bitmap)',260),row(16.5,'neutral'),
            row(18,'forward',ly=.3),row(21,'neutral'),
            row(22,'hold B+Y pause for 1s',2560),row(23,'neutral after pause')]
    if name=='dropout':
        return rows+[row(14,'walk toggle R2',16),row(14.2,'neutral'),
            row(15,'forward',ly=.3),row(19,'remote publication interrupted',enabled=False),
            row(20,'remote resumed with stale forward request',ly=.3),row(21,'neutral after restore'),
            row(22,'START after fault must not rearm',4),row(22.2,'neutral after fault')]
    if name.startswith('disconnect-'):
        direction=name.removeprefix('disconnect-')
        axes={'static':{},'forward':dict(ly=.3),'lateral':dict(lx=-.3),
              'yaw':dict(rx=-.4),'combo':dict(ly=.35,lx=.25,rx=.3)}[direction]
        motion=[] if direction=='static' else [row(14,'walk toggle R2',16),row(14.2,'neutral'),row(15,direction+' before loss',**axes)]
        return rows+motion+[
            row(19,'remote publication interrupted; no new input',enabled=False),
            row(24,'restore old nonneutral request; must stay stopped',**(axes or dict(ly=.3))),
            row(26,'neutral after restore; no authorization yet'),
            row(27,'nonneutral START; must stay stopped',4,ly=.3),
            row(27.2,'neutral again; still no authorization'),
            row(29,'neutral START; explicit remote reauthorization',4),
            row(29.2,'neutral after authorization; stance retained'),
            row(31,'new R2 walk request',16),row(31.2,'neutral walking mode'),
            row(32,'new forward command after authorization',ly=.3),row(36,'new sticks centered'),
            row(37,'return to stance R2',16),row(37.2,'final stable stance')]
    if name=='button-return':
        return rows+[row(14,'walk toggle R2',16),row(14.2,'neutral'),row(15,'forward',ly=.3),
            row(18,'unknown A button held; stick centered',256),
            row(20,'button released with centered stick'),
            row(23,'ordinary pause B+Y',2560),row(23.2,'final stable stance')]
    if name=='pause':
        return rows+[row(14,'walk toggle R2',16),row(14.2,'neutral'),
            row(15,'forward',ly=.3),row(21,'neutral'),row(23,'ordinary pause B+Y',2560),
            row(23.2,'neutral after pause')]
    if name=='exit':return rows
    raise ValueError('remote scenario')


def remote_row(rows,elapsed):
    current=rows[0]
    for item in rows:
        if item['at']>elapsed:break
        current=item
    return current


def sim_worker(spec):
    isolated()
    os.environ.setdefault('PYGAME_HIDE_SUPPORT_PROMPT','1')
    import numpy as np
    import mujoco
    from sim2real.minimal.config import load_config
    from sim2real.minimal.runtime_log import RuntimeLogger
    from sim2real.utils.robot import Robot
    cfg=load_config(); configure_sdk()
    bridge_module=load_original('sim2real.utils.sdk2py_bridge.unitree.round3_original','sim2real/utils/sdk2py_bridge/unitree/unitree_sdk2py_bridge.py')
    base_module=load_original('original_sim_pd','sim2real/sim_env/base_sim.py')
    from sim2real.utils.sdk2py_bridge.base.basic_sdk2py_bridge import ElasticBand
    # Original constructor dependencies and exact original compute/packing methods.
    model=mujoco.MjModel.from_xml_path(cfg['ROBOT_SCENE']); model.opt.timestep=.005
    data=mujoco.MjData(model)
    if spec['initial']=='default':
        data.qpos[:7]=[0,0,.79,1,0,0,0];data.qpos[7:]=cfg['DEFAULT_DOF_ANGLES']
    elif spec['initial']=='perturbed':
        data.qpos[:7]=[0,0,.79,1,0,0,0];data.qpos[7:]=np.asarray(cfg['DEFAULT_DOF_ANGLES'])+.015*np.sin(np.arange(29))
    elif spec['initial']=='upper-perturbed':
        data.qpos[:7]=[0,0,.79,1,0,0,0];data.qpos[7:]=cfg['DEFAULT_DOF_ANGLES']
        data.qpos[7+15:]+=.012*np.cos(np.arange(14))
    elif spec['initial']!='xml': raise ValueError('initial fixture')
    mujoco.mj_forward(model,data)
    command_log=RuntimeLogger(spec['command_trace'],capacity=1024,max_bytes=128*1024**2)
    state_log=RuntimeLogger(spec['state_trace'],capacity=2048,max_bytes=128*1024**2)
    experiment_start=[None]
    class Bridge(bridge_module.UnitreeSdk2Bridge):
        def __init__(self):
            self.robot=Robot(cfg);self.mj_model=model;self.mj_data=data;self.free_base=True
            self.num_motor=29;self.torque_limit=np.asarray(cfg['motor_effort_limit_list']);self.use_sensor=False
            self.have_frame_sensor_=False;self.joystick=None;self.count=0;self.latest_rx=None;self.applied_rx=None;self.pending=deque()
            self._init_sdk_components();self.current_command=(self.low_cmd,None)
            # HG machine5 is an explicit isolated fixture, not an arbitrary firmware claim.
            self.low_state.mode_machine=5;self.low_state.mode_pr=0
            for m in self.low_state.motor_state: m.mode=1;m.motorstate=0;m.temperature[:]=[25,25];m.vol=48
        def LowCmdHandler(self,msg):
            if msg:
                self.latest_rx=time.monotonic();self.count+=1
                delay=spec['command_delay_ms']/1000 if experiment_start[0] is not None and self.latest_rx-experiment_start[0]>=spec['delay_at'] else 0
                if not command_log.record(dict(kind='command_received',received_at=self.latest_rx,count=self.count,crc=int(msg.crc),delay_s=delay)):
                    raise RuntimeError('command measurement logger failed')
                if delay:self.pending.append((self.latest_rx+delay,msg,self.latest_rx))
                else:self.low_cmd=msg;self.applied_rx=self.latest_rx;self.current_command=(msg,self.latest_rx)  # original assignment plus atomic measurement pair
    bridge=Bridge()
    original_write=bridge.low_state_puber.Write;pending_states=deque();state_counts={'written':0,'suppressed':0}
    def state_write(msg):
        now=time.monotonic()
        if spec.get('state_stop_at') is not None and experiment_start[0] is not None and now-experiment_start[0]>=spec['state_stop_at']:
            state_counts['suppressed']+=1
            if not state_log.record(dict(kind='state_suppressed',tick=int(msg.tick),generated_at=now,elapsed=now-experiment_start[0])):raise RuntimeError('state logger failed')
            return True
        delay=spec['state_delay_ms']/1000 if experiment_start[0] is not None and now-experiment_start[0]>=spec['delay_at'] else 0
        if delay:pending_states.append((now+delay,copy.deepcopy(msg),now));return True
        if not state_log.record(dict(kind='state_published',tick=int(msg.tick),generated_at=now,published_at=now,delay_s=0)):raise RuntimeError('state logger failed')
        state_counts['written']+=1
        return original_write(msg)
    bridge.low_state_puber.Write=state_write
    foot_geoms={side:set() for side in ('left','right')}
    for geom in range(model.ngeom):
        ancestors=set();body=int(model.geom_bodyid[geom])
        while body:ancestors.add(body);body=int(model.body_parentid[body])
        for side in foot_geoms:
            if model.body(side+'_ankle_roll_link').id in ancestors:foot_geoms[side].add(geom)
    ground_shift=0.
    if spec.get('grounded'):
        # Translate only the experiment initial free base. Preserve the original
        # joint reference/model and do not reposition after support release.
        sphere=int(mujoco.mjtGeom.mjGEOM_SPHERE)
        bottoms=[float(data.geom_xpos[g,2]-model.geom_size[g,0])
                 for side in foot_geoms for g in foot_geoms[side]
                 if int(model.geom_type[g])==sphere and model.geom_contype[g]]
        if not bottoms:raise RuntimeError('original foot contact spheres missing')
        ground_shift=-.0005-min(bottoms)
        data.qpos[2]+=ground_shift;mujoco.mj_forward(model,data)
    initial_qpos=data.qpos.copy()
    sim=base_module.BaseSimulator.__new__(base_module.BaseSimulator)
    sim.robot_bridge=SimpleNamespace(low_cmd=bridge.low_cmd,num_motor=bridge.num_motor,torque_limit=bridge.torque_limit);sim.mj_data=data;sim.torques=np.zeros(29)
    sim.logger=type('Log',(),{'error':lambda *x:None})()
    band=ElasticBand();fixed=data.qpos[:7].copy(); start=None;deadline=time.monotonic();index=0
    qframes=[];ftimes=[];release=False;fall=False;error=None;clips=0;published=0;command_previous=None
    logger=RuntimeLogger(spec['physics_trace'],capacity=1024,max_bytes=2*1024**3)
    from unitree_sdk2py.idl.default import unitree_go_msg_dds__WirelessController_
    remote=unitree_go_msg_dds__WirelessController_()
    remote_rows=spec.get('remote_events',[]);remote_publishes=0;remote_last=None
    remote_log=RuntimeLogger(spec.get('remote_trace',str(Path(spec['out'])/'remote-tx.jsonl')),capacity=2048,max_bytes=128*1024**2)
    observe_until=None;control_stopped_at=None;command_subscriber_closed_at=None
    try:
        Path(spec['sim_ready']).write_text('ready')
        end=time.monotonic()+spec['seconds']+50
        while time.monotonic()<end:
            now=time.monotonic();elapsed=-1 if start is None else now-start
            if Path(spec['stop']).exists():
                if not spec.get('observe_after_s'):break
                if observe_until is None:
                    control_stopped_at=now;observe_until=now+spec['observe_after_s']
                if now>=observe_until:break
            if start is None and Path(spec['start']).exists(): start=float(Path(spec['start']).read_text());experiment_start[0]=start;elapsed=now-start
            if start is not None and elapsed>spec['seconds']+.2 and observe_until is None:break
            # Before controller construction completes, provide bounded fresh fixture
            # feedback without running gravity; physical time begins on ready signal.
            if spec['support']!='elastic-original':data.xfrc_applied[:]=0  # finite support fixture clears legacy residual
            support=spec['support']!='none' and (start is None or elapsed<spec['release_at'])
            if support and spec['support'] in ('elastic','elastic-original'):
                data.xfrc_applied[model.body('torso_link').id,:3]=band.Advance(data.qpos[:3],data.qvel[:3])
            if not support:release=True
            if spec.get('command_disconnect_at') is not None and elapsed>=spec['command_disconnect_at'] and command_subscriber_closed_at is None:
                bridge.low_cmd_suber.Close();command_subscriber_closed_at=time.monotonic()
                if not command_log.record(dict(kind='command_subscriber_closed',time=command_subscriber_closed_at,elapsed=elapsed,count=bridge.count)):raise RuntimeError('command logger failed')
            while pending_states and pending_states[0][0]<=now:
                _,msg,generated=pending_states.popleft();original_write(msg)
                state_counts['written']+=1
                if not state_log.record(dict(kind='state_published',tick=int(msg.tick),generated_at=generated,published_at=time.monotonic(),delay_s=now-generated)):raise RuntimeError('state logger failed')
            while bridge.pending and bridge.pending[0][0]<=now:
                _,bridge.low_cmd,bridge.applied_rx=bridge.pending.popleft();bridge.current_command=(bridge.low_cmd,bridge.applied_rx)
            if remote_rows and (published%4==0):
                r=remote_row(remote_rows,max(0.,elapsed))
                if r['enabled']:
                    remote.keys=r['keys'];remote.lx,remote.ly,remote.rx,remote.ry=r['axes']
                    bridge.wireless_controller_puber.Write(remote);remote_publishes+=1
                remote_last=dict(r,published_at=time.monotonic(),count=remote_publishes)
                if not remote_log.record(dict(kind='remote_published' if r['enabled'] else 'remote_suppressed',
                    elapsed=elapsed,**remote_last)):raise RuntimeError('remote logger failed')
            bridge.PublishLowState();published+=1
            if start is None:
                # Original bridge tick=data.time. Advance tick during startup only;
                # state remains identical and fixture is explicitly not physics.
                data.time+=.005
            else:
                cmd,applied_rx=bridge.current_command
                sim.robot_bridge.low_cmd=cmd  # one actual DDS command for original PD and measurement
                base_module.BaseSimulator.compute_torques(sim)
                requested=np.asarray([m.tau+m.kp*(m.q-data.qpos[7+i])+m.kd*(m.dq-data.qvel[6+i]) for i,m in enumerate(cmd.motor_cmd[:29])])
                clips+=int(np.any(abs(requested)>bridge.torque_limit))
                data.ctrl[:6]=0;data.ctrl[6:]=sim.torques
                before=data.qpos.copy();velocity_before=data.qvel.copy();apply_at=time.monotonic();mujoco.mj_step(model,data)
                if support and spec['support']=='fixed':
                    data.qpos[:7]=fixed;data.qvel[:6]=0;mujoco.mj_forward(model,data)
                if index%4==0:
                    contacts={'left':0.,'right':0.};contact_counts={'left':0,'right':0}
                    for c in range(data.ncon):
                        ct=data.contact[c];force=np.zeros(6);mujoco.mj_contactForce(model,data,c,force)
                        for side in contacts:
                            if ct.geom1 in foot_geoms[side] or ct.geom2 in foot_geoms[side]:
                                contacts[side]+=float(force[0]);contact_counts[side]+=1
                    quat=data.qpos[3:7];w,x,y,z=quat
                    rpy=[float(np.arctan2(2*(w*x+y*z),1-2*(x*x+y*y))),float(np.arcsin(np.clip(2*(w*y-z*x),-1,1)))]
                    qtarget=np.asarray([m.q for m in cmd.motor_cmd[:29]])
                    row=dict(kind='physics',time=now,elapsed=elapsed,sim_time=data.time,support=support,support_kind=spec['support'],
                        height=float(data.qpos[2]),rpy=rpy,qpos=data.qpos.tolist(),qvel=data.qvel.tolist(),physics_sample_at=time.monotonic(),
                        target=qtarget.tolist(),kp=[m.kp for m in cmd.motor_cmd[:29]],kd=[m.kd for m in cmd.motor_cmd[:29]],
                        pd_q_before=before[7:].tolist(),pd_dq_before=velocity_before[6:].tolist(),physics_apply_at=apply_at,pd_request=requested.tolist(),ctrl=sim.torques.tolist(),actuator_force=data.actuator_force[6:].tolist(),
                        contact_force=contacts,contact_count=contact_counts,command_rx_at=bridge.latest_rx,applied_command_rx_at=applied_rx,command_count=bridge.count,command_crc=int(cmd.crc),
                        command_age_s=None if applied_rx is None else apply_at-applied_rx,applied_support_force=data.xfrc_applied[model.body('torso_link').id,:3].tolist(),
                        remote=remote_last,controller_stopped=control_stopped_at is not None,
                        command_step=None if command_previous is None else float(np.max(abs(qtarget-command_previous))))
                    command_previous=qtarget.copy()
                    if not logger.record(row):raise RuntimeError('physics logger failed')
                    qframes.append(data.qpos.copy());ftimes.append(elapsed)
                index+=1
                if not np.isfinite(data.qpos).all() or data.qpos[2]<.25:
                    fall=True;Path(spec['stop']).touch();break
            # Remote and semantic-script experiments are mutually exclusive.
            # Only the selected experiment source publishes remote inputs.
            deadline+=.005;time.sleep(max(0,deadline-time.monotonic()))
    except BaseException:
        error=traceback.format_exc()
    finally:
        logger.close();command_log.close();state_log.close();remote_log.close()
        for channel,method in [(bridge.low_cmd_suber,'Close'),(bridge.low_state_puber,'Close'),(bridge.wireless_controller_puber,'Close')]:
            try:getattr(channel,method)()
            except Exception:pass
        np.savez_compressed(spec['frames'],time=np.asarray(ftimes),qpos=np.asarray(qframes))
        write(spec['sim_result'],dict(status='FAIL' if error or fall or logger.error or command_log.error or state_log.error or remote_log.error or not index else 'PASS',error=error,fall=fall,release_seen=release,started=start is not None,last_elapsed_s=elapsed,physics_duration_s=index*.005,
            physics_steps=index,state_publishes=published,command_callbacks=bridge.count,torque_clip_steps=clips,
            state_actual_write_calls=state_counts['written'],state_suppressed_calls=state_counts['suppressed'],
            initial_qpos=initial_qpos.tolist(),ground_shift_m=ground_shift,remote_publishes=remote_publishes,
            remote_log_error=remote_log.error,controller_stopped_at=control_stopped_at,observe_after_s=spec.get('observe_after_s',0),
            command_subscriber_closed_at=command_subscriber_closed_at,
            final_height=float(data.qpos[2]),logger_error=logger.error,command_log_error=command_log.error,state_log_error=state_log.error,source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
            bridge_source=str(ROOT.parent/'FALCON-original/sim2real/utils/sdk2py_bridge/unitree/unitree_sdk2py_bridge.py'),
            original_pd_method=True,original_hg_publish_method=True,network_initialized=True,real_robot_authorized=False))
    return 1 if error or fall else 0


def control_worker(spec,*,progress):
    isolated()
    from sim2real.deployment import run_session
    from sim2real.minimal.engine import Engine
    from sim2real.minimal.sdk_backend import CppSdkTransport
    from sim2real.minimal.pacing import Pacer
    from sim2real.minimal.runtime_log import RuntimeLogger
    from sim2real.admission import deployment_digest
    from sim2real.minimal.config import load_config
    logger=RuntimeLogger(spec['timing_trace'],max_bytes=1024**3)
    orig_cycle=Engine.cycle;orig_wait=Pacer.wait;orig_send=CppSdkTransport.send;release=[None];last_complete=[None];send_times=[None]
    def send(transport,*args,**kwargs):
        before=time.monotonic()
        try:return orig_send(transport,*args,**kwargs)
        finally:send_times[0]=dict(sdk_call_before=before,sdk_call_after=time.monotonic())
    def cycle(engine,*args,**kwargs):
        started=kwargs.get('started_at',time.perf_counter());send_times[0]=None
        try:return orig_cycle(engine,*args,**kwargs)
        finally:
            done=time.perf_counter();r=engine.robot.last_write
            frame=next((item for item in reversed(engine.ring) if item.get('kind')=='input' and item['time']>=started),None)
            row=dict(kind='timing',planned_release=release[0],actual_start=started,complete=done,
                wakeup_delay=None if release[0] is None else started-release[0],
                deadline_error=None if release[0] is None else done-release[0]-.02,
                snapshot_received_at=None if frame is None else frame['received_at'],
                snapshot_tick=None if frame is None else frame['tick'],
                state=None if frame is None else frame['state'][0],
                state_sample_at=None if frame is None else frame['time'],
                state_age_s=None if frame is None else frame['time']-frame['received_at'],
                receipt=dict(r) if isinstance(r,dict) else str(r),phase=engine.phase,steps=engine.history_commits,
                desired_height=float(engine.core.base_height_command[0,0]),send_times=send_times[0],takeover_pending=engine.takeover_pending,
                remote=None if engine.robot.remote is None else dict(keys=engine.robot.remote[0],axes=engine.robot.remote[1],received_at=engine.robot.remote[2]),
                input_armed=engine.input.armed,
                remote_latched=getattr(engine.input,'lost',None),remote_recovery_pending=getattr(engine.input,'recovery_pending',None),
                remote_age_s=None if engine.input.last_received is None else done-engine.input.last_received,
                control_confirmed=engine.robot.control_confirmed,transport_revoked=engine.robot.revoked,
                transport_reason=engine.robot.reason,reason=engine.reason,
                lin_vel_command=engine.core.lin_vel_command.tolist(),
                ang_vel_command=engine.core.ang_vel_command.tolist(),stand_command=engine.core.stand_command.tolist())
            if not logger.record(row):raise RuntimeError('experiment timing logger failed')
            last_complete[0]=done
    def wait(pacer):
        entered=time.monotonic();out=orig_wait(pacer);woke=time.monotonic();release[0]=pacer.deadline
        if not logger.record(dict(kind='pacer',sleep_enter=entered,woke_at=woke,planned_release=pacer.deadline,skipped_periods=out)):raise RuntimeError('pacer measurement logger failed')
        return out
    class Observe:
        def __getattr__(self,n):return getattr(progress,n)
        def ready(self):Path(spec['start']).write_text(str(time.monotonic()));progress.ready()
    Engine.cycle=cycle;Pacer.wait=wait;CppSdkTransport.send=send
    try:
        options=dict(mode='sdk-test',backend='cpp_sdk',seconds=spec['seconds'],
            input_script=None if spec.get('remote_events') else spec['inputs'],
            output_dir=spec['out'],label='M-control')
        return run_session(options,progress=Observe())
    finally:
        Engine.cycle=orig_cycle;Pacer.wait=orig_wait;CppSdkTransport.send=orig_send;logger.close()


def run(args):
    isolated()
    from scripts.profile_production import isolated_environment
    from sim2real.minimal.supervisor import run_supervised
    out=args.output.resolve();out.mkdir(parents=True,exist_ok=False)
    remote_events=remote_scenario(args.remote_scenario) if args.remote_scenario else []
    spec=dict(out=str(out),seconds=args.seconds,initial=args.initial,support=args.support,release_at=args.release_at,
        grounded=args.grounded,remote_scenario=args.remote_scenario,remote_events=remote_events,
        remote_trace=str(out/'remote-tx.jsonl'),observe_after_s=args.observe_after_s,
        start=str(out/'control-start'),stop=str(out/'stop'),command_delay_ms=args.command_delay_ms,state_delay_ms=args.state_delay_ms,state_stop_at=args.state_stop_at,command_disconnect_at=args.command_disconnect_at,delay_at=args.delay_at,command_trace=str(out/'commands-rx.jsonl'),state_trace=str(out/'states-tx.jsonl'),sim_ready=str(out/'sim-ready'),inputs=str(out/'inputs.json'),
        physics_trace=str(out/'physics.jsonl'),timing_trace=str(out/'timing.jsonl'),sim_result=str(out/'sim.json'),frames=str(out/'frames.npz'))
    write(spec['inputs'],[] if remote_events else [r for r in scenario(args.scenario) if r['at']<args.seconds]);write(out/'spec.json',spec)
    env=isolated_environment();env.update(MUJOCO_GL='egl',OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1',MKL_NUM_THREADS='1')
    os.environ.update(env)
    p=None;result={};err=None
    with (out/'sim.log').open('x') as log:
        p=subprocess.Popen([sys.executable,str(Path(__file__).resolve()),'--sim-worker',str(out/'spec.json')],env=env,cwd=ROOT,stdout=log,stderr=subprocess.STDOUT)
        try:
            until=time.monotonic()+15
            while not Path(spec['sim_ready']).exists():
                if p.poll() is not None:raise RuntimeError('sim failed startup; sim.log')
                if time.monotonic()>until:raise TimeoutError('sim startup')
                time.sleep(.01)
            if args.variant=='M':
                result=run_supervised('scripts.dds_sim2sim','control_worker',args=(spec,),startup_timeout=30,stall_timeout=.1)
            else:
                with (out/'A-control.log').open('x') as alog:
                    a=subprocess.run([sys.executable,str(ROOT/'scripts/original_dds_control.py'),str(out/'spec.json')],cwd=ROOT,env=env,stdout=alog,stderr=subprocess.STDOUT,timeout=args.seconds+40)
                    result={'exitcode':a.returncode}
        except BaseException:err=traceback.format_exc()
        finally:
            Path(spec['stop']).touch()
            try:p.wait(timeout=max(6,args.observe_after_s+2))
            except subprocess.TimeoutExpired:p.terminate();p.wait(timeout=3)
    write(out/'summary.json',dict(variant=args.variant,seconds=args.seconds,controller=result,sim_exit=p.returncode,error=err,
        sim=json.loads(Path(spec['sim_result']).read_text()) if Path(spec['sim_result']).exists() else None,real_robot_authorized=False))
    summary=json.loads((out/'summary.json').read_text());sim_result=summary['sim'] or {}
    controller_ok=result.get('status')=='COMPLETED' and (result.get('result') or {}).get('status')=='PASS' if args.variant=='M' else result.get('exitcode')==0
    complete=sim_result.get('started',False) and sim_result.get('last_elapsed_s',-1)>=args.seconds-.1
    physical_ok=sim_result.get('status')=='PASS' and complete and (args.seconds<=args.release_at or sim_result.get('release_seen') is True)
    summary.update(experiment_status='PASS' if controller_ok and physical_ok and not err and p.returncode==0 else 'FAIL',controller_ok=controller_ok,physical_completed=complete)
    (out/'summary.json').write_text(json.dumps(summary,indent=2))
    print(json.dumps(dict(variant=args.variant,seconds=args.seconds,experiment_status=summary['experiment_status'],controller_status=result.get('status'),status=(result.get('result') or {}).get('status'),reason=(result.get('result') or {}).get('reason'),sim=summary['sim'],error=err),indent=2))
    return 0 if summary['experiment_status']=='PASS' else 1


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--sim-worker',type=Path);p.add_argument('--variant',choices=['A','M'],default='M')
    p.add_argument('--seconds',type=float,default=32);p.add_argument('--output',type=Path,default=OUT/'smoke')
    p.add_argument('--initial',choices=['default','perturbed','upper-perturbed','xml'],default='default');p.add_argument('--support',choices=['fixed','elastic','elastic-original','none'],default='fixed')
    p.add_argument('--release-at',type=float,default=11.1);p.add_argument('--scenario',choices=['entry','motion','special'],default='motion')
    p.add_argument('--state-delay-ms',type=float,default=0);p.add_argument('--command-delay-ms',type=float,default=0);p.add_argument('--delay-at',type=float,default=16)
    p.add_argument('--state-stop-at',type=float,help='Stop actual HG publication at elapsed seconds; physics/remote continue. Isolated fault injection only.')
    p.add_argument('--command-disconnect-at',type=float,help='Close actual LowCmd subscriber at elapsed seconds; native send must detect no DDS match. Isolated fault injection only.')
    p.add_argument('--remote-scenario',choices=['basic','entry','nonneutral','held','dropout','pause','exit','disconnect-static','disconnect-forward','disconnect-lateral','disconnect-yaw','disconnect-combo','button-return'])
    p.add_argument('--grounded',action='store_true',help='Place original foot contact spheres on the floor at experiment initialization only')
    p.add_argument('--observe-after-s',type=float,default=0,help='Keep physics/remote running after controller stops; report endpoint persistence, never rearm control')
    a=p.parse_args()
    if not 0<=a.observe_after_s<=10:p.error('observe-after-s must be 0..10')
    if a.state_stop_at is not None and not 0<a.state_stop_at<a.seconds:p.error('state-stop-at must lie inside the experiment')
    if a.command_disconnect_at is not None and not 0<a.command_disconnect_at<a.seconds:p.error('command-disconnect-at must lie inside the experiment')
    if a.remote_scenario and a.scenario!='motion':p.error('remote-scenario excludes semantic scenario')
    if a.sim_worker:return sim_worker(json.loads(a.sim_worker.read_text()))
    return run(a)

if __name__=='__main__':raise SystemExit(main())
