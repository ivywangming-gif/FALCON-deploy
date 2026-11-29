#!/usr/bin/env python3
"""Offline A/E/M comparison: original policy_action, frozen Engine, candidate Engine.

Requires a separate loopback-only network namespace, despite never loading an SDK.
A keeps the original constructor, IK, observation/history, inference, lifecycle and
BasicCommandSender packing. Only device I/O, keyboard/rate and ONNX thread options
are adapted. E/M execute Engine.cycle. This is a diagnostic, not motion admission
or a replacement for the strict, deadline-enforced production soak.
"""
from __future__ import annotations

import argparse
import ast
import datetime
import importlib.metadata
import platform
import hashlib
import importlib.util
import json
import logging
import os
import socket
from pathlib import Path
import subprocess
import sys
import time
import types

ROOT = Path(__file__).resolve().parents[1]
THREADS = {key: "1" for key in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS", "BLIS_NUM_THREADS", "NUMEXPR_NUM_THREADS")}


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def isolated():
    interfaces = sorted(name for _, name in socket.if_nameindex())
    if interfaces != ["lo"]:
        raise RuntimeError("run in an independent network namespace containing only lo")
    return interfaces


def load_file(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


def original_policy(config, state, plant, source, clock):
    """Keep the actual upstream constructor and full periodic policy_action."""
    # Deny every communication entry before importing any original module.
    def forbidden(*args, **kwargs):
        raise RuntimeError("device operation forbidden in offline A baseline")

    for name in ("unitree_sdk2py", "unitree_sdk2py.core", "unitree_sdk2py.core.channel", "unitree_sdk2py.idl", "unitree_sdk2py.idl.unitree_go", "unitree_sdk2py.idl.unitree_go.msg", "unitree_sdk2py.idl.unitree_go.msg.dds_"):
        sys.modules[name] = types.ModuleType(name)
    sys.modules["unitree_sdk2py.core.channel"].ChannelSubscriber = forbidden
    sys.modules["unitree_sdk2py.core.channel"].ChannelFactoryInitialize = forbidden
    sys.modules["unitree_sdk2py.idl.unitree_go.msg.dds_"].WirelessController_ = object
    for name, attr in (("loop_rate_limiters", "RateLimiter"), ("sshkeyboard", "listen_keyboard")):
        sys.modules[name] = types.ModuleType(name)
        setattr(sys.modules[name], attr, forbidden)

    comm = types.ModuleType("sim2real.utils.comm")
    comm.create_state_processor = lambda _: state
    comm.create_command_sender = forbidden
    sys.modules[comm.__name__] = comm
    from sim2real.rl_policy.loco_manip.loco_manip import LocoManipPolicy
    from sim2real.rl_policy import base_policy

    basic = load_file("falcon_original_sender", source / "sim2real/utils/comm/command_sender/base/basic_command_sender.py").BasicCommandSender

    class OfflineSender(basic):
        def _init_sdk_components(self):
            self.commands = [types.SimpleNamespace() for _ in range(29)]
            self.last_target = None

        def send_command(self, q, dq, tau, dof_pos_latest=None):
            import numpy as np
            # Exact original per-motor packing, including no_action zero-PD branch.
            self._fill_motor_commands(self.commands, q, dq, tau)
            self.last_target = np.asarray(q).copy()
            plant.target = np.array([m.q for m in self.commands])
            plant.kp = np.array([m.kp for m in self.commands])
            plant.kd = np.array([m.kd for m in self.commands])
            plant.last_accepted_target = plant.target.copy()
            plant.total_sent += 1

    comm.create_command_sender = OfflineSender
    base_policy.create_command_sender = OfflineSender
    base_policy.BasePolicy._init_sdk_components = lambda self: setattr(self, "sdk_type", "unitree")

    def inputs(self):
        self.logger = logging.getLogger("falcon.original.offline")
        self.use_joystick = False
    base_policy.BasePolicy._init_input_handlers = inputs
    # Only phase clock is replaced, to provide identical logical input time.
    base_policy.time = types.SimpleNamespace(perf_counter=clock)
    policy = LocoManipPolicy(config, config["model_path"], rl_rate=50, policy_action_scale=0.25)
    return policy


def instrument(policy):
    import numpy as np
    timings = {}
    calls = {}
    for name in ("get_q_tau", "check_self_collision", "get_target_waypoint_error"):
        obj = policy.upper_body_controller
        fn = getattr(obj, name)
        def measured(*args, _fn=fn, _name=name, **kwargs):
            start = time.perf_counter()
            try:
                return _fn(*args, **kwargs)
            finally:
                timings[_name] = timings.get(_name, 0.0) + time.perf_counter() - start
                calls[_name] = calls.get(_name, 0) + 1
        setattr(obj, name, measured)
    infer = policy.policy
    def captured(obs):
        policy.diagnostic_input = obs["actor_obs"].copy()
        start = time.perf_counter()
        out = infer(obs)
        timings["onnx"] = time.perf_counter() - start
        policy.diagnostic_action = np.asarray(out).copy()
        return out
    policy.policy = captured
    return timings, calls


def worker(args):
    isolated()
    os.environ.update(THREADS)
    source = Path(args.source).resolve()
    shared = Path(args.shared).resolve()
    sys.path.insert(0, str(shared))
    sys.path.insert(0, str(source))
    import numpy as np
    import onnxruntime as ort
    import yaml
    # Use CPU and one ORT thread uniformly. The original policy setup still runs.
    session = ort.InferenceSession
    def uniform_session(*pargs, **kwargs):
        opts = ort.SessionOptions()
        opts.intra_op_num_threads = opts.inter_op_num_threads = 1
        kwargs["sess_options"] = opts
        kwargs["providers"] = ["CPUExecutionProvider"]
        return session(*pargs, **kwargs)
    ort.InferenceSession = uniform_session
    # Import the same plant source for every variant, including A.
    state_module = load_file("falcon_diagnostic_shared_state", shared / "sim2real/minimal/state.py")
    # Select only the unchanged shared plant classes. Importing runner.py here
    # would import Engine and contaminate A's original policy module namespace.
    tree = ast.parse((shared / "sim2real/minimal/runner.py").read_text())
    definitions = ast.Module(body=[node for node in tree.body if isinstance(node, ast.ClassDef) and node.name in ("LogicalClock", "MujocoRobot")], type_ignores=[])
    plant_namespace = {"np": np, "StateReceiver": state_module.StateReceiver, "math": __import__("math")}
    exec(compile(definitions, str(shared / "sim2real/minimal/runner.py"), "exec"), plant_namespace)
    clock = plant_namespace["LogicalClock"]()
    # This diagnostic measures wakeup lateness separately from its logical 50Hz
    # control input. It never stamps a stale real feedback frame as new.
    config_path = source / "sim2real/config/g1/g1_29dof_falcon.yaml"
    if args.variant == "A":
        config = yaml.safe_load(config_path.read_text())
        for key in ("model_path", "ROBOT_SCENE", "ASSET_FILE", "ASSET_ROOT"):
            config[key] = str((shared / "sim2real" / config[key]).resolve())
    else:
        from sim2real.minimal.config import load_config
        config = load_config(config_path)
        # All variants consume identical assets and ONNX bytes.
        for key in ("model_path", "ROBOT_SCENE", "ASSET_FILE", "ASSET_ROOT"):
            config[key] = str(shared / Path(config[key]).relative_to(source))
    plant_config = dict(config)
    # Original names incorrectly label pitch/yaw. The common plant's topology
    # guard uses the URDF names; A keeps its unchanged original policy config.
    plant_config["dof_names"] = yaml.safe_load((shared / "sim2real/config/g1/g1_29dof_falcon.yaml").read_text())["dof_names"]
    plant = plant_namespace["MujocoRobot"](plant_config, clock)
    plant.data.qpos[7:] += np.array([0.04 * np.sin(i + 0.4) for i in range(29)])
    plant.mujoco.mj_forward(plant.model, plant.data)
    state = types.SimpleNamespace(robot_state_data=None)
    engine = None
    if args.variant == "A":
        policy = original_policy(config, state, plant, source, clock)
    else:
        from sim2real.minimal.engine import Engine
        engine = Engine(config, plant, clock=clock, collision_check=args.ablation not in ("collision-off", "both-off"))
        policy = engine.core
        if args.ablation in ("reachability-off", "both-off"):
            # Offline diagnostic only, never a deployment configuration option.
            policy.upper_body_controller.get_target_waypoint_error = lambda *args: 0.0
    implementation_files = {name: str(Path(module.__file__).resolve()) for name, module in sys.modules.items() if name in ("sim2real.rl_policy.base_policy", "sim2real.rl_policy.dec_loco.dec_loco", "sim2real.rl_policy.loco_manip.loco_manip", "sim2real.utils.arm_ik.robot_arm_ik", "sim2real.utils.arm_ik.robot_arm_ik_g1_23dof")}
    if any(not Path(path).is_relative_to(source) for path in implementation_files.values()):
        raise RuntimeError("comparison contaminated by a different source tree")
    timings, calls = instrument(policy)
    mode = args.mode
    # E/M initialization warmup restores history; A starts with original zeros.
    targets, obs, actions, refs, qpos, durations, intervals, rows = [], [], [], [], [], [], [], []
    cpu_durations = []
    previous_start = None
    cumulative = {}
    collisions = []
    cycle_timings = {}
    error = None
    phase = "ACTIVE" if mode == "replay" else "INITIALIZING"
    if engine:
        engine.phase = "ACTIVE" if mode == "replay" else "HOLD"
    elif mode == "replay":
        policy._handle_start_policy()
    events = {0: "i", 550: "]", 700: "=", 710: "w", 800: "z", 900: "o"}
    if args.resume:
        events.update({1050: "]"})
    started_utc = datetime.datetime.now(datetime.timezone.utc).isoformat()
    start_wall = time.perf_counter()
    deadline = start_wall
    try:
        for i in range(args.steps):
            clock.now = 1.0 + i * 0.02
            if mode == "replay":
                data = np.zeros((1, 141))
                data[0, 3] = 1
                data[0, 7:36] = np.asarray(config["DEFAULT_DOF_ANGLES"]) + 0.015 * np.sin(np.arange(29) + i * .013)
                data[0, 39:42] = [.002 * np.sin(i * .01), .001, 0]
                data[0, 42:71] = .015 * .013 / .02 * np.cos(np.arange(29) + i * .013)
                snapshot = plant.receiver.ingest(data, tick=i * 20, mode_machine=5)
                if i == args.steps // 2:
                    policy.handle_joystick_button("R1+up")
            else:
                snapshot = plant.update()
                data = snapshot.data.copy()
                if i in events:
                    key = events[i]
                    if engine:
                        engine.input.keyboard(key)
                    else:
                        policy.handle_keyboard_button(key)
                if i == 550:
                    # The shared support lift is removed at the same logical tick.
                    plant.support = False
            state.robot_state_data = data
            timings.clear()
            calls.clear()
            tick = time.perf_counter()
            tick_cpu = time.thread_time()
            if previous_start is not None:
                intervals.append(tick - previous_start)
            previous_start = tick
            if engine:
                record = engine.cycle(budget=False, sampling_guard=False)
                if record is None:
                    error = f"{engine.phase}: {engine.reason}"
                    break
                target = plant.last_accepted_target.copy()
                phase = engine.phase
            else:
                policy.policy_action()
                record = {}
                target = plant.last_accepted_target.copy()
                phase = "INIT" if policy.get_ready_state else ("ACTIVE" if policy.use_policy_action else "PAUSE")
            cpu_durations.append(time.thread_time() - tick_cpu)
            durations.append(time.perf_counter() - tick)
            for name, value in record.get("timing", {}).items():
                cycle_timings.setdefault(name, []).append(value)
            for name, value in timings.items():
                cumulative.setdefault(name, []).append(value)
            collisions.append(calls.get("check_self_collision", 0))
            targets.append(target)
            obs.append(policy.diagnostic_input[0])
            actions.append(policy.diagnostic_action[0])
            refs.append(policy.ref_upper_dof_pos[0].copy())
            qpos.append(plant.data.qpos.copy())
            rows.append(dict(step=i, phase=phase, duration_s=durations[-1], timing=record.get("timing", {}), kp_min=float(np.min(plant.kp)), kd_min=float(np.min(plant.kd))))
            if mode == "closed-loop":
                plant.advance()
                if plant.data.qpos[2] < .25 or not np.isfinite(plant.data.qpos).all():
                    error = "plant fell below 0.25m or nonfinite state"
                    break
            if args.wall_clock:
                deadline += .02
                time.sleep(max(0, deadline - time.perf_counter()))
    except Exception as exc:
        error = f"{type(exc).__name__}: {exc}"
    finally:
        if engine:
            engine.close()
        else:
            plant.close()
    def stats(v):
        a = np.asarray(v)
        return {} if not len(a) else {"n": len(a), "p50_ms": float(np.quantile(a, .5) * 1e3), "p95_ms": float(np.quantile(a, .95) * 1e3), "p99_ms": float(np.quantile(a, .99) * 1e3), "max_ms": float(np.max(a) * 1e3), "over_20ms": int(np.sum(a > .02))}
    out = Path(args.output)
    out.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(out.with_suffix(".npz"), targets=targets, observations=obs, actions=actions, references=refs, qpos=qpos, durations_s=durations, thread_cpu_s=cpu_durations, intervals_s=intervals)
    target_array = np.asarray(targets)
    deltas = np.max(np.abs(np.diff(target_array, axis=0)), axis=1) if len(target_array) > 1 else np.zeros(0)
    report = dict(started_utc=started_utc, platform=platform.platform(), python=sys.version, dependencies={name: importlib.metadata.version(name) for name in ("numpy", "casadi", "onnxruntime", "mujoco")}, implementation_files=implementation_files, thread_cpu=stats(cpu_durations), engine_timings={k: stats(v[10:]) for k, v in cycle_timings.items()}, variant=args.variant, source=str(source), source_commit=subprocess.check_output(["git", "-C", str(source), "rev-parse", "HEAD"], text=True).strip(), policy_source_sha256=sha(source / "sim2real/rl_policy/loco_manip/loco_manip.py"), engine_source_sha256=sha(source / "sim2real/minimal/engine.py") if args.variant != "A" else None, ik_source_sha256=sha(source / "sim2real/utils/arm_ik/robot_arm_ik.py"), active_ik_source_sha256=sha(source / "sim2real/utils/arm_ik/robot_arm_ik_g1_23dof.py"), model_sha256=sha(config["model_path"]), shared_plant_sha256=sha(shared / "sim2real/minimal/runner.py"), original_config_sha256=sha(config_path), mode=mode, ablation=args.ablation, wall_clock=args.wall_clock, diagnostic_deadline_gate_disabled=True, note="No SDK/transport/admission exercised. Physical bounds retained; extra collision/reachability checks are controlled solely by the named offline ablation. Timing disabled only in this isolated comparison.", steps=len(rows), requested_steps=args.steps, logical_seconds=len(rows) * .02, elapsed_s=time.perf_counter() - start_wall, error=error, compute_all=stats(durations), warmup_discarded=10, compute=stats(durations[10:]), intervals=stats(intervals[10:]) if args.wall_clock else None, components={k: stats(v[10:]) for k, v in cumulative.items()}, collision_calls_per_cycle=sorted(set(collisions)), max_target_delta_rad=float(np.max(deltas)) if len(deltas) else None, takeover_delta_rad=float(deltas[549]) if len(deltas) > 549 else None, pause_pd=rows[900] if len(rows) > 900 else None, transition_rows=[rows[n] for n in (0, 499, 500, 549, 550, 551, 900, 901, 1050) if len(rows) > n], base_height_min=float(np.min(np.asarray(qpos)[:, 2])) if qpos else None, base_height_final=float(plant.data.qpos[2]) if qpos else None)
    out.write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report))
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--original", type=Path, default=ROOT.parent / "FALCON-original")
    parser.add_argument("--existing", type=Path, default=ROOT.parent / "FALCON-deploy-e35d262")
    parser.add_argument("--candidate", type=Path, default=ROOT)
    parser.add_argument("--output-dir", type=Path, default=ROOT / "evidence/minimal-linux/chains")
    parser.add_argument("--steps", type=int, default=1200)
    parser.add_argument("--mode", choices=("replay", "closed-loop"), default="replay")
    parser.add_argument("--wall-clock", action="store_true")
    parser.add_argument("--resume", action="store_true")
    parser.add_argument("--variants", default="AEM", help="serial subset of AEM")
    parser.add_argument("--ablation", choices=("checks-on", "collision-off", "reachability-off", "both-off"), default="checks-on")
    parser.add_argument("--variant", choices=("A", "E", "M"), help=argparse.SUPPRESS)
    parser.add_argument("--source", help=argparse.SUPPRESS)
    parser.add_argument("--shared", help=argparse.SUPPRESS)
    parser.add_argument("--output", help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.variant:
        return worker(args)
    isolated()
    if args.steps < 11 or not args.variants or not set(args.variants) <= set("AEM"):
        parser.error("steps must be >=11 and variants a nonempty subset of AEM")
    for name in ("original", "existing", "candidate"):
        setattr(args, name, getattr(args, name).resolve())
    args.output_dir = args.output_dir.resolve()
    args.output_dir.mkdir(parents=True, exist_ok=True)
    results = {}
    for variant, source in (("A", args.original), ("E", args.existing), ("M", args.candidate)):
        if variant not in args.variants:
            continue
        output = args.output_dir / f"{args.mode}-{variant}.json"
        cmd = [sys.executable, str(Path(__file__).resolve()), "--variant", variant, "--source", str(source), "--shared", str(args.candidate), "--output", str(output), "--mode", args.mode, "--steps", str(args.steps), "--ablation", args.ablation]
        if args.wall_clock:
            cmd.append("--wall-clock")
        if args.resume:
            cmd.append("--resume")
        with output.with_suffix(".log").open("w") as log:
            subprocess.run(cmd, cwd=source, env={**os.environ, **THREADS, "PYTHONNOUSERSITE": "1", "PYTHONPATH": str(source)}, stdout=log, stderr=subprocess.STDOUT, check=True)
        results[variant] = json.loads(output.read_text())
        print(variant, results[variant]["steps"], results[variant]["error"], flush=True)
    if args.mode == "replay" and set(results) == set("AEM"):
        import numpy as np
        arrays = {key: np.load(args.output_dir / f"replay-{key}.npz") for key in results}
        comparison = {}
        for key in ("E", "M"):
            comparison[key] = {}
            for name in ("targets", "observations", "actions", "references"):
                a, b = arrays["A"][name], arrays[key][name]
                n = min(len(a), len(b))
                comparison[key][name] = dict(compared_rows=n, max_abs_error=float(np.max(abs(a[:n] - b[:n]))) if n else None, equal_shape=a.shape == b.shape)
        results["same_input_comparison"] = comparison
    (args.output_dir / f"{args.mode}-comparison.json").write_text(json.dumps(results, indent=2) + "\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
