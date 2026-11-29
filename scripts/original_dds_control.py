#!/usr/bin/env python3
"""Isolated Sim2Sim driver for the pinned, complete upstream A controller.

Only the DDS namespace, resource locations, ONNX CPU threads and headless input
are adapted. The original constructor, IK, observation/history, policy_action,
state processor, command packing, CRC and Python SDK Write all execute unchanged.
Run as a fresh child process: python scripts/original_dds_control.py spec.json.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time
import traceback

ROOT = Path(__file__).resolve().parents[1]
ORIGINAL_COMMIT = "a967a6d8494f57777cf8d266a644ac8e45833301"
RESOURCE_KEYS = ("model_path", "ROBOT_SCENE", "ASSET_FILE", "ASSET_ROOT")


def _signal_file(path, payload):
    if path:
        target = Path(path)
        target.parent.mkdir(parents=True, exist_ok=True)
        temporary = target.with_name(target.name + ".tmp")
        temporary.write_text(json.dumps(payload))
        temporary.replace(target)


def _event(policy, event):
    """Apply shared semantic inputs to upstream handlers/command variables."""
    kind, value = event["kind"], event.get("value")
    if kind in ("initialize", "policy", "pause"):
        getattr(policy, {"initialize": "_handle_init_state", "policy": "_handle_start_policy", "pause": "_handle_stop_policy"}[kind])()
    elif kind == "shutdown":
        return False  # Upstream has no shutdown protocol; stop its write loop.
    elif kind == "keyboard":
        policy.handle_keyboard_button(value)
    elif kind == "stand":
        if bool(policy.stand_command[0, 0]) != bool(value):
            policy._handle_stand_command()
    elif kind == "velocity":
        policy.lin_vel_command[0] = value[:2]
        policy.ang_vel_command[0, 0] = value[2]
    elif kind == "height":
        policy.base_height_command[0, 0] = value
    elif kind == "waist":
        policy.waist_dofs_command[0] = value
    elif kind == "hand_delta":
        # Shared Cartesian displacement [x,y,z] moves both original targets.
        # A six-vector gives separate left/right Cartesian displacements.
        left, right = (value, value) if len(value) == 3 else (value[:3], value[3:])
        if len(left) != 3 or len(right) != 3:
            raise ValueError("hand_delta requires 3 or 6 Cartesian values")
        for side, delta in (("left", left), ("right", right)):
            for axis, amount in zip("xyz", delta):
                name = f"EE_{side}_{axis}"
                setattr(policy, name, getattr(policy, name) + amount)
        policy.update_waypoints()
    else:
        raise ValueError(f"unknown shared semantic input: {kind}")
    return True


def run(spec, progress=None):
    """Execute real upstream DDS control; return a summary also saved to disk."""
    interfaces = sorted(name for _, name in socket.if_nameindex())
    if interfaces != ["lo"]:
        raise RuntimeError("A DDS control requires a separate network namespace containing only lo")
    if int(spec.get("domain", 177)) != 177 or spec.get("interface", "lo") != "lo":
        raise ValueError("only isolated domain 177 on lo is permitted")
    source = Path(spec.get("source", ROOT.parent / "FALCON-original")).resolve()
    shared = Path(spec.get("shared", ROOT)).resolve()
    out = Path(spec["out"])
    out.mkdir(parents=True, exist_ok=True)
    summary_path = out / "A-control-summary.json"
    stop_file = spec.get("stop_file", spec.get("stop"))
    summary = {"variant": "A", "interfaces": interfaces, "net_namespace": os.readlink("/proc/self/ns/net"), "domain": 177, "topic_prefix": "rt/falcon_round2", "source": str(source), "cycles": 0, "writes": 0, "error": None}
    previous_handlers = {}
    channels, policy = [], None
    stopping = {"reason": None}
    trace = None
    try:
        commit = subprocess.check_output(["git", "-C", str(source), "rev-parse", "HEAD"], text=True).strip()
        summary["source_commit"] = commit
        if commit != ORIGINAL_COMMIT:
            raise RuntimeError(f"upstream A source must be pinned at {ORIGINAL_COMMIT}")
        if any(name == "sim2real" or name.startswith("sim2real.") for name in sys.modules):
            raise RuntimeError("A must run in a fresh child before importing any current sim2real modules")
        for key in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS", "BLIS_NUM_THREADS", "NUMEXPR_NUM_THREADS"):
            os.environ[key] = "1"
        os.environ["PYGAME_HIDE_SUPPORT_PROMPT"] = "1"
        sys.path.insert(0, str(source))
        import numpy as np
        import onnxruntime as ort
        import yaml
        from unitree_sdk2py.core import channel

        # Real SDK objects, with only the three upstream topic names remapped.
        factory, publisher, subscriber = channel.ChannelFactoryInitialize, channel.ChannelPublisher, channel.ChannelSubscriber
        topics = {f"rt/{name}": f"rt/falcon_round2/{name}" for name in ("lowstate", "lowcmd", "wirelesscontroller")}

        def isolated_factory(id=0, networkInterface=None):
            if id != 177 or networkInterface != "lo":
                raise RuntimeError("upstream attempted non-isolated DDS initialization")
            if getattr(channel.ChannelFactory, "_ChannelFactory__initialized", False):
                raise RuntimeError("DDS already initialized; A requires a fresh child")
            # Match the C++ production diagnostic's loopback discovery boundary.
            # The original _init_sdk_components still invokes the actual SDK.
            channel.ChannelConfigHasInterface = '''<CycloneDDS><Domain Id="any"><General>
      <Interfaces><NetworkInterface name="lo" multicast="false"/></Interfaces>
      <AllowMulticast>false</AllowMulticast></General><Discovery>
      <Peers><Peer Address="127.0.0.1"/></Peers><ParticipantIndex>auto</ParticipantIndex>
      <MaxAutoParticipantIndex>32</MaxAutoParticipantIndex></Discovery></Domain></CycloneDDS>'''
            summary["dds_config_sha256"] = hashlib.sha256(channel.ChannelConfigHasInterface.encode()).hexdigest()
            return factory(id, networkInterface)

        def endpoint(constructor, name, message_type):
            if name not in topics:
                raise RuntimeError(f"unexpected upstream DDS topic: {name}")
            result = constructor(topics[name], message_type)
            channels.append(result)
            return result

        channel.ChannelFactoryInitialize = isolated_factory
        channel.ChannelPublisher = lambda name, message_type: endpoint(publisher, name, message_type)
        channel.ChannelSubscriber = lambda name, message_type: endpoint(subscriber, name, message_type)
        real_session = ort.InferenceSession

        def uniform_session(*args, **kwargs):
            options = ort.SessionOptions()
            options.intra_op_num_threads = options.inter_op_num_threads = 1
            kwargs.update(sess_options=options, providers=["CPUExecutionProvider"])
            return real_session(*args, **kwargs)

        ort.InferenceSession = uniform_session
        config = yaml.safe_load((source / "sim2real/config/g1/g1_29dof_falcon.yaml").read_text())
        resources = spec.get("config")
        if isinstance(resources, str):
            resource_file = Path(resources).resolve()
            resources = yaml.safe_load(resource_file.read_text())
            resource_base = shared / "sim2real"
        else:
            resources = resources or {}
            resource_base = shared / "sim2real"
        for key in RESOURCE_KEYS:
            config[key] = str((resource_base / resources.get(key, config[key])).resolve())
        config.update(DOMAIN_ID=177, INTERFACE="lo", USE_JOYSTICK=bool(spec.get("remote_events")))
        summary["model_sha256"] = hashlib.sha256(Path(config["model_path"]).read_bytes()).hexdigest()
        summary["resources"] = {key: config[key] for key in RESOURCE_KEYS}
        if spec.get("expected_model_sha256") and summary["model_sha256"] != spec["expected_model_sha256"]:
            raise RuntimeError("shared original ONNX hash differs from the required model")

        from sim2real.rl_policy import base_policy
        from sim2real.rl_policy.loco_manip.loco_manip import LocoManipPolicy
        from sim2real.utils.comm.state_processor.unitree.unitree_state_processor import UnitreeStateProcessor
        received = {"count": 0, "rx_ns": None, "tick": None}
        real_handler = UnitreeStateProcessor.LowStateHandler_hg

        def received_state(self, message):
            real_handler(self, message)
            received.update(count=received["count"] + 1, rx_ns=time.monotonic_ns(), tick=int(message.tick), mode_machine=int(message.mode_machine), mode_pr=int(message.mode_pr))

        UnitreeStateProcessor.LowStateHandler_hg = received_state
        # Keep the real rate handler. Suppress only the interactive input thread.
        if not spec.get("remote_events"):
            base_policy.BasePolicy._init_input_device = lambda self: setattr(self, "use_joystick", False)
        constructed_ns = time.monotonic_ns()
        policy = LocoManipPolicy(config, config["model_path"], rl_rate=50, policy_action_scale=0.25)
        summary["construction_seconds"] = (time.monotonic_ns() - constructed_ns) / 1e9
        summary["implementation_files"] = {name: str(Path(module.__file__).resolve()) for name, module in sys.modules.items() if name.startswith("sim2real.") and getattr(module, "__file__", None)}
        if any(not Path(path).is_relative_to(source) for path in summary["implementation_files"].values()):
            raise RuntimeError("upstream A imports were contaminated by another source tree")
        summary["hg_extra_header_attributes"] = {key: getattr(policy.command_sender.low_cmd, key) for key in ("level_flag", "gpio")}
        summary["adapter_boundaries"] = ["domain177/lo and private topic mapping", "shared absolute asset/model paths", "CPU ONNX one thread", "headless scripted semantic input", "startup-only valid state wait", "delegating measurement spies"]
        summary["unchanged_original_behaviors"] = ["full constructor/IK/observation/history/inference/control/send chain", "initial history zeros", "current-state-dependent 500-cycle initialization", "unblended policy takeover", "pause clears PD gains", "no runtime state-age/CRC/command-owner gate", "no shutdown command protocol"]
        wait_ns = time.monotonic_ns()
        while True:
            state = policy.state_processor.robot_state_data
            if state is not None and state.shape == (1, 141) and np.isfinite(state).all() and 0.9 <= np.linalg.norm(state[0, 3:7]) <= 1.1:
                break
            if time.monotonic_ns() - wait_ns > float(spec.get("state_timeout", 15)) * 1e9:
                raise TimeoutError("upstream startup adapter received no finite valid HG LowState")
            if stop_file and Path(stop_file).exists():
                raise RuntimeError("simulation requested stop before the first valid state")
            time.sleep(0.005)
        summary["startup_state_wait_seconds"] = (time.monotonic_ns() - wait_ns) / 1e9

        captured = {}
        real_policy = policy.policy

        def capture_policy(observation):
            captured["actor_obs"] = observation["actor_obs"].reshape(-1).tolist()
            before = time.monotonic_ns()
            result = real_policy(observation)
            captured.update(raw_action=np.asarray(result).reshape(-1).tolist(), onnx_ns=time.monotonic_ns() - before)
            return result

        policy.policy = capture_policy
        real_inference = policy.rl_inference

        def capture_inference(state):
            # This is the exact array read by policy_action, while DDS callbacks
            # may replace the processor's latest array concurrently.
            captured["state_q"] = state[0, 7:36].tolist()
            captured["state_dq"] = state[0, 42:71].tolist()
            captured["state_quaternion"] = state[0, 3:7].tolist()
            captured["state_gyroscope"] = state[0, 39:42].tolist()
            return real_inference(state)

        policy.rl_inference = capture_inference
        real_write = policy.command_sender.lowcmd_publisher_.Write

        def capture_write(message, *args, **kwargs):
            write_start_ns = time.monotonic_ns()
            result = real_write(message, *args, **kwargs)
            write_end_ns = time.monotonic_ns()
            summary["writes"] += 1
            captured.update(write_start_ns=write_start_ns, write_end_ns=write_end_ns, write_result=result, command_crc=int(message.crc), mode_machine=int(message.mode_machine), mode_pr=int(message.mode_pr))
            for field in ("q", "dq", "kp", "kd", "tau"):
                captured[f"command_{field}"] = [float(getattr(motor, field)) for motor in message.motor_cmd[:29]]
            return result

        policy.command_sender.lowcmd_publisher_.Write = capture_write
        events = spec.get("inputs", spec.get("input_script", []))
        if isinstance(events, str):
            events = json.loads(Path(events).read_text())
        if isinstance(events, dict):
            events = events["events"]
        events = sorted(events, key=lambda event: float(event["at"]))
        if spec.get("remote_events") and events:
            raise ValueError("remote experiment forbids scripted semantic or keyboard inputs")
        summary["inputs"] = events
        summary["remote_events"] = spec.get("remote_events", [])
        summary["input_source"] = "original WirelessController_ callback + original process_joystick_input" if spec.get("remote_events") else "semantic script"
        for signum in (signal.SIGINT, signal.SIGTERM):
            previous_handlers[signum] = signal.getsignal(signum)
            signal.signal(signum, lambda number, frame: stopping.update(reason=f"signal:{number}"))
        trace = (out / "A-control.jsonl").open("w", buffering=1024 * 1024)
        start_ns = time.monotonic_ns()
        summary["start_ns"] = start_ns
        _signal_file(spec.get("ready_file", spec.get("ready")), {"ready_ns": start_ns, "first_state": received})
        _signal_file(spec.get("control_start_file", spec.get("control_start")), {"start_ns": start_ns})
        if spec.get("start"):
            # The common physics child reads this boundary as float seconds.
            target = Path(spec["start"])
            temporary = target.with_name(target.name + ".tmp")
            temporary.write_text(str(start_ns / 1e9))
            temporary.replace(target)
        event_index, last_start_ns = 0, None
        while (time.monotonic_ns() - start_ns) / 1e9 < float(spec["seconds"]):
            if stopping["reason"] or (stop_file and Path(stop_file).exists()):
                stopping["reason"] = stopping["reason"] or "simulation_stop_file"
                break
            cycle_start_ns = time.monotonic_ns()
            elapsed = (cycle_start_ns - start_ns) / 1e9
            applied = []
            while event_index < len(events) and float(events[event_index]["at"]) <= elapsed:
                event = events[event_index]
                applied.append(event)
                event_index += 1
                if not _event(policy, event):
                    stopping["reason"] = "scripted_shutdown"
                    break
            if stopping["reason"]:
                break
            if spec.get("remote_events") and policy.wc_msg is not None:
                policy.process_joystick_input()
            captured.clear()
            frame_metadata = dict(received)
            phase = "INITIALIZING" if policy.get_ready_state else "ACTIVE" if policy.use_policy_action else "HOLD"
            try:
                policy.policy_action()
            except BaseException as exc:
                trace.write(json.dumps({"i": summary["cycles"], "elapsed": elapsed, "start_ns": cycle_start_ns, "end_ns": time.monotonic_ns(), "phase": phase, "events": applied, "state": frame_metadata, "error": f"{type(exc).__name__}: {exc}", **captured}, separators=(",", ":"), allow_nan=False) + "\n")
                raise
            cycle_end_ns = time.monotonic_ns()
            row = {"i": summary["cycles"], "elapsed": elapsed, "start_ns": cycle_start_ns, "end_ns": cycle_end_ns, "duration_ns": cycle_end_ns - cycle_start_ns, "interval_ns": None if last_start_ns is None else cycle_start_ns - last_start_ns, "phase": phase, "init_count": policy.init_count, "events": applied, "state": frame_metadata, "reference": policy.ref_upper_dof_pos.reshape(-1).tolist(), "desired_height": float(policy.base_height_command[0, 0]), "waist": policy.waist_dofs_command.reshape(-1).tolist(), "ee_left": policy.waypoints_left[0].translation.tolist(), "ee_right": policy.waypoints_right[0].translation.tolist(), "linear_velocity_command": policy.lin_vel_command.reshape(-1).tolist(), "angular_velocity_command": policy.ang_vel_command.reshape(-1).tolist(), "stand": int(policy.stand_command[0, 0]),
                   "remote": None if not spec.get("remote_events") or policy.wc_msg is None else dict(keys=int(policy.wc_msg.keys),axes=[float(policy.wc_msg.lx),float(policy.wc_msg.ly),float(policy.wc_msg.rx),float(policy.wc_msg.ry)]), **captured}
            trace.write(json.dumps(row, separators=(",", ":"), allow_nan=False) + "\n")
            summary["cycles"] += 1
            last_start_ns = cycle_start_ns
            if progress:
                progress(row)
            policy.rate.sleep()
        summary.update(stop_reason=stopping["reason"] or "duration", end_ns=time.monotonic_ns(), received=dict(received))
    except BaseException as exc:
        summary.update(error=f"{type(exc).__name__}: {exc}", traceback=traceback.format_exc(), end_ns=time.monotonic_ns())
    finally:
        if trace:
            trace.close()
        # Close real DDS objects without fabricating an upstream shutdown command.
        for endpoint in reversed(channels):
            try:
                endpoint.Close()
            except Exception as exc:
                summary.setdefault("close_errors", []).append(str(exc))
        for signum, handler in previous_handlers.items():
            signal.signal(signum, handler)
        summary_path.write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n")
    return summary


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("spec", type=Path)
    arguments = parser.parse_args()
    result = run(json.loads(arguments.spec.read_text()))
    print(json.dumps({key: result.get(key) for key in ("variant", "cycles", "writes", "stop_reason", "error")}))
    raise SystemExit(1 if result["error"] else 0)
