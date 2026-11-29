"""Offline wall-clock runners; physical simulation and memory soak stay distinct."""

from __future__ import annotations

from collections import defaultdict
import json
import math
import multiprocessing as mp
from pathlib import Path
import queue
import select
import sys
import threading
import time

import numpy as np

from .config import load_config, provenance
from .engine import Engine, MemoryRobot
from .pacing import Pacer
from .runtime_log import RuntimeLogger, environment_metadata, read_trace
from .state import StateReceiver, StateSnapshot
from .supervisor import run_supervised


class LogicalClock:
    def __init__(self):
        self.now = 1.0

    def __call__(self):
        return self.now


class MujocoRobot:
    """Same scene, order, PD and .005s*4 physics contract as the original YAML."""

    mode = "sim"

    def __init__(self, config, clock):
        import mujoco

        self.mujoco = mujoco
        self.config, self.clock = config, clock
        self.model = mujoco.MjModel.from_xml_path(config["ROBOT_SCENE"])
        self.data = mujoco.MjData(self.model)
        names = [self.model.joint(i).name for i in range(1, self.model.njnt)]
        if names != config["dof_names"] or (
            self.model.nq,
            self.model.nv,
            self.model.nu,
        ) != (36, 35, 35):
            raise ValueError("MuJoCo topology mismatch")
        if not np.array_equal(self.model.actuator_trnid[6:, 0], np.arange(1, 30)):
            raise ValueError("MuJoCo actuator order mismatch")
        self.model.opt.timestep = config["SIMULATE_DT"]
        self.substeps = round(0.02 / self.model.opt.timestep)
        if abs(self.substeps * self.model.opt.timestep - 0.02) > 1e-12:
            raise ValueError("physics timestep does not divide policy period")
        self.data.qpos[2:7] = [0.79, 1, 0, 0, 0]
        self.data.qpos[7:] = config["DEFAULT_DOF_ANGLES"]
        mujoco.mj_forward(self.model, self.data)
        self.receiver = StateReceiver(config, clock)
        self.target = None
        self.last_accepted_target = None
        self.total_sent = 0
        self.control_confirmed = True
        self.closed = False
        self.support = True
        self.torque = np.zeros(29)
        self.max_torque = np.zeros(29)
        self.torque_clips = 0
        self.kp, self.kd = np.array(config["MOTOR_KP"]), np.array(config["MOTOR_KD"])
        self.effort = np.array(config["motor_effort_limit_list"])
        self.push_force = np.zeros(3)
        self.push_until = 0.0
        self.root_body = int(self.model.jnt_bodyid[0])
        self.foot_geoms = {"left": set(), "right": set()}
        foot_bodies = {
            side: self.model.body(side + "_ankle_roll_link").id
            for side in self.foot_geoms
        }
        self.geom_labels = {}
        for i in range(self.model.ngeom):
            name = (
                self.model.geom(i).name
                or self.model.body(int(self.model.geom_bodyid[i])).name
                or "unnamed"
            )
            self.geom_labels[i] = name
            ancestors = set()
            body = int(self.model.geom_bodyid[i])
            while body:
                ancestors.add(body)
                body = int(self.model.body_parentid[body])
            for side, foot_body in foot_bodies.items():
                # Left sole collision spheres live in fixed dummy_lf children;
                # matching names or only the ankle body silently loses them.
                if foot_body in ancestors:
                    self.foot_geoms[side].add(i)

    def update(self):
        state = np.zeros((1, 141))
        state[0, 3:7] = self.data.qpos[3:7]
        state[0, 7:36] = self.data.qpos[7:]
        state[0, 39:42] = self.data.qvel[3:6]
        state[0, 42:71] = self.data.qvel[6:]
        state[0, 77:106] = self.torque
        state[0, 106:109] = self.data.qacc[:3]
        return self.receiver.ingest(
            state,
            tick=int(round(self.data.time * 1000)) % 2**32,
            mode_machine=5,
            motor_status=(0,) * 29,
        )

    def send(self, target, snapshot):
        if self.closed:
            return False
        self.target = np.array(target, copy=True)
        self.last_accepted_target = self.target.copy()
        self.total_sent += 1
        return True

    def advance(self):
        for _ in range(self.substeps):
            self.data.xfrc_applied[:] = 0
            if self.data.time < self.push_until:
                self.data.xfrc_applied[self.root_body, :3] = self.push_force
            tau = (
                np.zeros(29)
                if self.target is None
                else self.kp * (self.target - self.data.qpos[7:])
                - self.kd * self.data.qvel[6:]
            )
            self.torque_clips += int(np.any(abs(tau) > self.effort))
            self.torque = np.clip(tau, -self.effort, self.effort)
            self.max_torque = np.maximum(self.max_torque, abs(self.torque))
            self.data.ctrl[:6] = 0
            self.data.ctrl[6:] = self.torque
            self.mujoco.mj_step(self.model, self.data)
            if self.support:
                self.data.qpos[:7] = [0, 0, 0.79, 1, 0, 0, 0]
                self.data.qvel[:6] = 0
                self.mujoco.mj_forward(self.model, self.data)

    def push(self, force, duration):
        a = np.asarray(force, dtype=float)
        if (
            a.shape != (3,)
            or not np.isfinite(a).all()
            or not math.isfinite(duration)
            or duration <= 0
        ):
            raise ValueError("invalid TEST ONLY simulation push")
        self.push_force = a.copy()
        self.push_until = self.data.time + duration

    def foot_contacts(self):
        counts = {"left": 0, "right": 0}
        for contact in self.data.contact[: self.data.ncon]:
            if 0 not in (
                int(self.model.geom_bodyid[contact.geom1]),
                int(self.model.geom_bodyid[contact.geom2]),
            ):
                continue
            geoms = {int(contact.geom1), int(contact.geom2)}
            for side, ids in self.foot_geoms.items():
                if geoms & ids:
                    counts[side] += 1
        return counts

    def close(self):
        self.closed = True
        self.receiver.close()


def statistics(values, bound=0.02):
    a = np.asarray(values, dtype=float)
    if not len(a):
        return {"count": 0}
    return dict(
        count=len(a),
        mean_s=float(a.mean()),
        **{
            name + "_s": float(np.percentile(a, p))
            for name, p in (
                ("p50", 50),
                ("p95", 95),
                ("p99", 99),
                ("p99_9", 99.9),
                ("max", 100),
            )
        },
        over_20ms_count=int(np.count_nonzero(a > bound)),
        over_20ms_ratio=float(np.mean(a > bound)),
    )


def _load_script(path):
    if path is None:
        return []
    p = Path(path)
    if p.stat().st_size > 1024 * 1024:
        raise ValueError("input script exceeds 1MiB")
    entries = json.loads(p.read_text())
    if not isinstance(entries, list) or len(entries) > 10000:
        raise ValueError("input script must be a bounded list")
    previous = -1
    for entry in entries:
        if (
            not isinstance(entry, dict)
            or not math.isfinite(entry.get("at_s", -1))
            or entry["at_s"] < previous
        ):
            raise ValueError("input script times must be finite and ordered")
        previous = entry["at_s"]
    return entries


def apply_input(engine, item, now):
    for key in item.get("keyboard", []):
        if not isinstance(key, str):
            raise ValueError("keyboard input must be text")
        engine.input.keyboard(key)
    if item.get("remote") is not None:
        remote = item["remote"]
        engine.input.remote(
            remote["keys"], remote["axes"], remote.get("received_at", now)
        )
    if item.get("commands"):
        from sim2real.commands import Command, apply_command

        for value in item["commands"]:
            command = Command(
                value["kind"],
                value.get("value"),
                value["received_at"],
                value["valid_until"],
            )
            apply_command(engine, command, now=now)


def _pressure_cpu(stop, ready):
    ready.set()
    value = 1
    while not stop.is_set():
        for _ in range(10000):
            value = (value * 1664525 + 1013904223) & 0xFFFFFFFF


def _pressure_memory(stop, ready):
    storage = bytearray(128 * 1024 * 1024)
    for i in range(0, len(storage), 4096):
        storage[i] = 1
    ready.set()
    while not stop.wait(0.02):
        storage[0] ^= 1


class Pressure:
    def __init__(self):
        context = mp.get_context("spawn")
        self.stop = context.Event()
        self.processes = []
        self.started_at = time.monotonic()
        try:
            for target in (_pressure_cpu, _pressure_cpu, _pressure_memory):
                ready = context.Event()
                process = context.Process(target=target, args=(self.stop, ready))
                process.start()
                self.processes.append(process)
                if not ready.wait(10):
                    raise TimeoutError("stress worker startup")
            self.ready_at = time.monotonic()
        except BaseException:
            self.close()
            raise

    def close(self):
        started = time.monotonic()
        self.stop.set()
        for process in self.processes:
            process.join(timeout=0.2)
            if process.is_alive():
                process.terminate()
                process.join(timeout=0.2)
            if process.is_alive():
                process.kill()
                process.join(timeout=0.2)
        return dict(
            cpu_workers=2,
            memory_bytes=128 * 1024**2,
            started_at_monotonic=self.started_at,
            ready_at_monotonic=getattr(self, "ready_at", None),
            pids=[p.pid for p in self.processes],
            exitcodes=[p.exitcode for p in self.processes],
            workers_alive=[p.is_alive() for p in self.processes],
            cleanup_s=time.monotonic() - started,
        )


def _joint_summary(values):
    if not values:
        return None
    a = abs(np.asarray(values))
    return dict(
        mean_abs=a.mean(axis=0).tolist(),
        p50_abs=np.percentile(a, 50, axis=0).tolist(),
        p95_abs=np.percentile(a, 95, axis=0).tolist(),
        p99_abs=np.percentile(a, 99, axis=0).tolist(),
        p99_9_abs=np.percentile(a, 99.9, axis=0).tolist(),
        max_abs=a.max(axis=0).tolist(),
    )


def whole_loop(options, input_relay=None, *, progress):
    """Supervised target; no SDK or network is initialized in this runner."""
    config = load_config(options.get("config"))
    mode, seconds = options["mode"], options["seconds"]
    out = Path(options["output_dir"])
    out.mkdir(parents=True, exist_ok=True)
    trace = out / (options["label"] + ".jsonl")
    result_path = out / (options["label"] + ".json")
    if (
        trace.exists()
        or result_path.exists()
        or trace.with_suffix(".jsonl.gz").exists()
    ):
        raise FileExistsError("evidence label already exists")
    logger = RuntimeLogger(trace, max_bytes=1024**3)
    engine = robot = None
    samples = defaultdict(list)
    pressure = None
    phases = defaultdict(int)
    raw_count = 0
    skipped = 0
    active_at = support_removed_at = None
    version = provenance(config)
    started = None
    try:
        robot = (
            MujocoRobot(config, time.monotonic)
            if mode == "sim"
            else MemoryRobot(config)
        )
        engine = Engine(
            config,
            robot,
            logger=logger,
            original_ik=options["reference"] == "original",
            init_shape=options["init_shape"],
            rate_study=options.get("rate_study"),
            cancelled=lambda: progress.stop_requested,
        )
        from .integrity import IntegrityMonitor, runtime_paths

        engine.integrity = IntegrityMonitor(
            [engine.config, engine.core.config], runtime_paths(config), output_dir=out
        )
        inputs = _load_script(options.get("input_script"))
        input_index = 0
        robot.update()
        engine.authorize_offline()
        metadata = dict(
            kind="metadata",
            trace_schema=3,
            **version,
            environment=environment_metadata(),
            options=options,
            control_mode="MuJoCo physics"
            if mode == "sim"
            else "memory feedback soak; no physical dynamics",
            physics_dt=float(robot.model.opt.timestep) if mode == "sim" else None,
            physics_substeps=robot.substeps if mode == "sim" else None,
            gains=config["MOTOR_KP"],
            kd=config["MOTOR_KD"],
            init_target_samples=501,
            init_interval_seconds=10.0,
            policy_period_s=0.02,
            full_ik=options["reference"] == "original",
            fixed_reference_scope="DIAGNOSTIC ONLY"
            if options["reference"] == "fixed"
            else None,
            network_initialized=False,
        )
        metadata.update(
            foot_geometry=None
            if mode != "sim"
            else {
                side: {i: robot.geom_labels[i] for i in ids}
                for side, ids in robot.foot_geoms.items()
            },
            push_scope="TEST ONLY simulation root-body world-frame force; not approved for hardware",
            input_script=inputs,
            inference_request_ipc="N/A: direct IK and ONNX within whole-loop process",
        )
        import os
        from threadpoolctl import threadpool_info

        metadata["numeric_thread_environment"] = {
            key: os.environ.get(key)
            for key in (
                "OPENBLAS_NUM_THREADS",
                "OMP_NUM_THREADS",
                "VECLIB_MAXIMUM_THREADS",
                "MKL_NUM_THREADS",
                "NUMEXPR_NUM_THREADS",
                "BLIS_NUM_THREADS",
            )
        }
        metadata["native_thread_pools"] = threadpool_info()
        if any(pool["num_threads"] != 1 for pool in metadata["native_thread_pools"]):
            raise RuntimeError(
                "native numeric thread pool differs from verified single-thread configuration"
            )
        if not logger.record(metadata):
            raise OSError("metadata logger unavailable")
        if options.get("pressure"):
            pressure = Pressure()
            logger.record(
                dict(
                    kind="pressure_start",
                    monotonic=pressure.ready_at,
                    cpu_workers=2,
                    memory_bytes=128 * 1024**2,
                    pids=[p.pid for p in pressure.processes],
                )
            )
        pacer = Pacer()
        progress.ready()
        started = time.monotonic()
        last_start = None
        last_segment = None
        while time.monotonic() - started < seconds and not progress.stop_requested:
            loop_start = time.perf_counter()
            now = time.monotonic()
            elapsed = now - started
            if last_start is not None:
                samples["period_s"].append(now - last_start)
            last_start = now
            t = time.perf_counter()
            robot.update()
            samples["feedback_s"].append(time.perf_counter() - t)
            item = {"keyboard": []}
            if not inputs and not options.get("keyboard"):
                if engine.phase == "HOLD":
                    item["keyboard"] = ["i"]
                elif engine.phase == "READY":
                    item["keyboard"] = ["]"]
                elif engine.phase == "ACTIVE":
                    if active_at is None:
                        active_at = elapsed
                    segment = (
                        int((elapsed - active_at) / (2.0 if mode == "sim" else 15.0))
                        % 8
                    )
                    if segment != last_segment:
                        if segment % 2 == 0:
                            item["keyboard"] = ["o"]
                        else:
                            item["keyboard"] = (
                                ["z"]
                                + (["="] if not engine.core.stand_command[0, 0] else [])
                                + [{1: "w", 3: "a", 5: "e", 7: "s"}[segment]]
                            )
                        last_segment = segment
            else:
                while (
                    input_index < len(inputs) and inputs[input_index]["at_s"] <= elapsed
                ):
                    entry = inputs[input_index]
                    item["keyboard"].extend(entry.get("keyboard", []))
                    if "remote" in entry:
                        item["remote"] = entry["remote"]
                    if "force_world" in entry:
                        if mode != "sim":
                            raise ValueError("push requires physical sim mode")
                        robot.push(entry["force_world"], entry.get("duration_s", 0.2))
                        logger.record(
                            dict(
                                kind="push",
                                time=now,
                                force_world=entry["force_world"],
                                duration_s=entry.get("duration_s", 0.2),
                                threshold_review="TEST ONLY",
                            )
                        )
                    input_index += 1
            if input_relay is not None:
                channel, overflow = input_relay
                if overflow.value:
                    engine.fault("keyboard relay overflow/disconnected")
                    break
                for _ in range(64):
                    try:
                        item["keyboard"].append(channel.get_nowait())
                    except queue.Empty:
                        break
            t = time.perf_counter()
            try:
                apply_input(engine, item, now)
            except Exception as exc:
                engine.fault(f"input: {type(exc).__name__}: {exc}")
                progress.advance()
                break
            engine.record(
                dict(
                    kind="raw_input",
                    time=now,
                    keyboard=item["keyboard"],
                    remote=item.get("remote"),
                    control_confirmed=robot.control_confirmed,
                )
            )
            samples["input_and_log_s"].append(time.perf_counter() - t)
            raw_count += 1
            previous_target = (
                None
                if robot.last_accepted_target is None
                else robot.last_accepted_target.copy()
            )
            record = engine.cycle(
                started_at=loop_start,
                diagnostic_untrained=options.get("diagnostic_untrained", False),
            )
            for key, value in engine.last_timing.items():
                samples[key].append(value)
            phases[engine.phase] += 1
            if engine.phase == "ACTIVE" and active_at is None:
                active_at = elapsed
            if engine.phase in ("FAULT", "SHUTDOWN"):
                progress.advance()
                delta = (
                    np.zeros(29)
                    if previous_target is None or robot.last_accepted_target is None
                    else robot.last_accepted_target - previous_target
                )
                samples["joint_target_delta"].append(delta.copy())
                samples["whole_cycle_s"].append(time.perf_counter() - loop_start)
                break
            delta = (
                np.zeros(29)
                if previous_target is None or robot.last_accepted_target is None
                else robot.last_accepted_target - previous_target
            )
            samples["joint_target_delta"].append(delta.copy())
            if record is not None:
                limited = (
                    abs(
                        np.asarray(record["target"])
                        - np.clip(record["raw_target"], engine.lo, engine.hi)
                    )
                    > 1e-8
                )
                samples["rate_limited"].append(limited)
            if mode == "sim":
                if engine.phase == "ACTIVE" and robot.support:
                    robot.support = False
                    support_removed_at = elapsed
                q = robot.data.qpos
                tilt = float(np.arccos(np.clip(1 - 2 * np.sum(q[4:6] ** 2), -1, 1)))
                metric = dict(
                    kind="physics",
                    time=now,
                    sim_time=robot.data.time,
                    height=float(q[2]),
                    tilt=tilt,
                    tracking_error=0
                    if robot.target is None
                    else float(np.max(abs(robot.target - q[7:]))),
                    velocity=robot.data.qvel[:3].tolist(),
                    knees=q[[10, 16]].tolist(),
                    ankles=q[[11, 12, 17, 18]].tolist(),
                    support=robot.support,
                )
                w, x, y, z = q[3:7]
                tracking = (
                    np.zeros(29) if robot.target is None else robot.target - q[7:]
                )
                metric.update(
                    roll=float(
                        np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
                    ),
                    pitch=float(np.arcsin(np.clip(2 * (w * y - z * x), -1, 1))),
                    joint_position=q[7:].tolist(),
                    joint_velocity=robot.data.qvel[6:].tolist(),
                    target_delta=delta.tolist(),
                    joint_tracking_error=tracking.tolist(),
                    foot_contacts=robot.foot_contacts(),
                    total_contacts=int(robot.data.ncon),
                    applied_force_world=robot.push_force.tolist()
                    if robot.data.time < robot.push_until
                    else [0, 0, 0],
                )
                samples["joint_tracking_error"].append(tracking.copy())
                engine.record(metric)
                for name in ("height", "tilt", "tracking_error"):
                    samples[name].append(metric[name])
                t = time.perf_counter()
                robot.advance()
                samples["physics_s"].append(time.perf_counter() - t)
            t = time.perf_counter()
            progress.advance()
            samples["heartbeat_s"].append(time.perf_counter() - t)
            samples["whole_cycle_s"].append(time.perf_counter() - loop_start)
            skipped += pacer.wait()
        wall = time.monotonic() - started
        final_phase, reason = engine.phase, engine.reason
        requested_complete = (
            wall >= seconds and final_phase != "FAULT" and active_at is not None
        )
        engine.phase = "SHUTDOWN"  # irrevocably prohibit further control before cleanup
        progress.quiescent()
        result = dict(
            status="PASS" if requested_complete else "FAIL",
            mode=mode,
            reference=options["reference"],
            diagnostic=options["reference"] == "fixed",
            requested_seconds=seconds,
            wall_seconds=wall,
            simulated_seconds=float(robot.data.time) if mode == "sim" else None,
            cycles=raw_count,
            sent=robot.total_sent,
            history_commits=engine.history_commits,
            phase=final_phase,
            reason=reason,
            phases=dict(phases),
            active_at=active_at,
            support_removed_at=support_removed_at,
            skipped_deadlines=skipped,
            **version,
            timing={
                key: statistics(value)
                for key, value in samples.items()
                if key.endswith("_s")
            },
            physics=None
            if mode != "sim"
            else dict(
                min_height=min(samples["height"], default=None),
                max_tilt=max(samples["tilt"], default=None),
                max_tracking_error=max(samples["tracking_error"], default=None),
                max_torque=robot.max_torque.tolist(),
                torque_clips=robot.torque_clips,
            ),
            logger=dict(
                written_bytes=logger.written,
                dropped=logger.dropped,
                error=logger.error,
                queue_depth=logger.queue.qsize(),
            ),
            max_observed_rss=getattr(engine.integrity, "max_observed_rss", None),
            pacing=dict(method=pacer.method, qos_result=pacer.qos_result),
            network_initialized=False,
            trace=str(trace),
            qualification_scope="memory feedback actual model+IK lifecycle only"
            if mode == "soak"
            else "physical MuJoCo actual model+IK with explicit support fixture only during initialization",
        )
        engine.record(
            dict(
                kind="shutdown",
                total_sent=robot.total_sent,
                history_commits=engine.history_commits,
                phase=final_phase,
                reason=reason,
                wall_seconds=wall,
            )
        )
        engine.close()
        engine = None
        result["joint_target_delta"] = _joint_summary(samples["joint_target_delta"])
        result["joint_tracking_error"] = _joint_summary(samples["joint_tracking_error"])
        result["rate_study"] = dict(
            requested=options.get("rate_study"),
            limited_cycles=int(
                np.count_nonzero(np.any(samples["rate_limited"], axis=1))
            )
            if samples["rate_limited"]
            else 0,
            per_joint_limited_cycles=np.sum(samples["rate_limited"], axis=0).tolist()
            if samples["rate_limited"]
            else [0] * 29,
        )
        result["pressure"] = None if pressure is None else pressure.close()
        pressure = None
        result["end_provenance"] = provenance(config)
        result["source_unchanged"] = version == result["end_provenance"]
        if not result["source_unchanged"]:
            result["status"] = "FAIL"
            result["reason"] = "source/config/model changed during run"
        result["logger"].update(
            written_bytes=logger.written,
            queue_depth=logger.queue.qsize(),
            error=logger.error,
        )
        result["period_over_25ms_count"] = int(
            np.count_nonzero(np.asarray(samples["period_s"]) > 0.025)
        )
        result["sampling_guard_qualified"] = not result["period_over_25ms_count"]
        result["compute_deadline_qualified"] = not np.any(
            np.asarray(samples["whole_cycle_s"]) > 0.02
        )
        result["strict_50hz_period_qualified"] = not np.any(
            np.asarray(samples["period_s"]) > 0.02
        )
        result["timing_qualified"] = (
            result["compute_deadline_qualified"]
            and result["strict_50hz_period_qualified"]
        )
        result["diagnostic_untrained"] = options.get("diagnostic_untrained", False)
        result["timing_sample_scope"] = (
            "all attempted cycles including failed cycle; failure_elapsed_s until rejection; SDK timing only for attempted writes"
        )
        result["background_logger_timing"] = dict(
            serialization_s=statistics(list(logger.serialization_times)),
            write_flush_s=statistics(list(logger.write_times)),
            retained_window=262144,
            total_written_records=logger.timed_records,
        )
        if logger.error:
            result["status"] = "FAIL"
            result["logger"]["error"] = logger.error
        result_path.write_text(json.dumps(result, indent=2) + "\n")
        return result
    finally:
        if pressure is not None:
            pressure.close()
        if engine is not None:
            engine.phase = "SHUTDOWN"
            progress.quiescent()
            engine.close()
        else:
            if robot is not None:
                robot.close()
            logger.close()


class KeyboardRelay:
    """Optional parent TTY relay; bounded single characters, exact terminal restore."""

    def __init__(self):
        import termios
        import tty

        if not sys.stdin.isatty():
            raise ValueError("--keyboard requires a TTY")
        self.fd = sys.stdin.fileno()
        self.settings = termios.tcgetattr(self.fd)
        self.termios = termios
        context = mp.get_context("spawn")
        self.queue = context.Queue(maxsize=64)
        self.overflow = context.Value("b", 0, lock=False)
        self.stop = threading.Event()
        self.thread = None
        try:
            tty.setcbreak(self.fd)
            self.thread = threading.Thread(
                target=self._read, name="falcon-keyboard-relay", daemon=True
            )
            self.thread.start()
        except BaseException:
            self.close()
            raise

    def _read(self):
        import os

        try:
            while not self.stop.is_set():
                if select.select([self.fd], [], [], 0.02)[0]:
                    value = os.read(self.fd, 1)
                    if not value:
                        self.overflow.value = 1
                        return
                    key = value.decode("utf-8", errors="strict")
                    self.queue.put_nowait("Escape" if key == "\x1b" else key)
        except Exception:
            self.overflow.value = 1

    def close(self):
        self.stop.set()
        if self.thread is not None:
            self.thread.join(timeout=0.1)
        self.termios.tcsetattr(self.fd, self.termios.TCSADRAIN, self.settings)
        self.queue.cancel_join_thread()
        self.queue.close()


def run(options):
    relay = KeyboardRelay() if options.get("keyboard") else None
    try:
        channel = None if relay is None else (relay.queue, relay.overflow)
        return run_supervised(
            __name__,
            "whole_loop",
            args=(options, channel),
            startup_timeout=30,
            stall_timeout=0.1,
        )
    finally:
        if relay is not None:
            relay.close()


def readiness(config):
    return dict(
        status="BLOCKED",
        real_motion_authorized=False,
        real_readonly_authorized=False,
        reason="Independent signed hardware review is required before real DDS creation; firmware, control ownership, physical limits and emergency procedures remain laboratory obligations",
        production_entry="python -m sim2real.minimal real|real-readonly --review-file <laboratory-signed.json>",
        **provenance(config),
        network_initialized=False,
    )


def self_check(config, reference="original"):
    robot = MemoryRobot(config)
    engine = Engine(config, robot, original_ik=reference == "original")
    try:
        robot.update()
        engine.authorize_offline()
        record = engine.cycle()
        if record is None or engine.phase == "FAULT":
            raise RuntimeError(engine.reason)
        return dict(
            status="PASS",
            scope="one actual model/IK memory cycle; not full acceptance",
            reference=reference,
            **provenance(config),
            network_initialized=False,
        )
    finally:
        engine.close()


def self_check_worker(config_path, reference, *, progress):
    return self_check(load_config(config_path), reference)


def replay_worker(path, config_path, *, progress):
    return replay(path, load_config(config_path), progress=progress)


def replay(path, config, *, progress=None):
    clock = LogicalClock()
    robot = MemoryRobot(config, clock)
    engine = None
    version = provenance(config)
    metadata = footer = None
    compared = inputs = 0
    pending = None
    expected_skip = False
    fault_seen = False
    try:
        for entry in read_trace(path):
            kind = entry.get("kind")
            if footer is not None:
                raise ValueError("records after shutdown")
            if kind == "metadata":
                if metadata is not None or entry.get("trace_schema") != 3:
                    raise ValueError("invalid replay metadata/schema")
                if any(entry.get(key) != value for key, value in version.items()):
                    raise ValueError("replay source/config/model version mismatch")
                metadata = entry
                opts = entry["options"]
                engine = Engine(
                    config,
                    robot,
                    clock=clock,
                    original_ik=opts["reference"] == "original",
                    init_shape=opts["init_shape"],
                    rate_study=opts.get("rate_study"),
                )
            elif kind == "raw_input":
                if engine is None:
                    raise ValueError("raw input before metadata")
                clock.now = entry["time"]
                robot.control_confirmed = entry["control_confirmed"]
                apply_input(engine, entry, clock.now)
            elif kind == "input":
                if engine is None:
                    raise ValueError("input before metadata")
                if pending is not None:
                    raise ValueError("previous input is missing its recorded output")
                if expected_skip:
                    raise ValueError("previous input is missing its sampling skip")
                clock.now = entry["time"]
                snap = StateSnapshot.create(
                    np.asarray(entry["state"]),
                    entry["received_at"],
                    entry["sequence"],
                    entry["tick"],
                    5,
                )
                with robot.receiver.lock:
                    robot.receiver.latest = snap
                    robot.receiver.sequence = snap.sequence
                if engine.phase == "WAITING":
                    engine.authorize_offline()
                if engine.core.events != entry["events"]:
                    raise ValueError("replay raw input events mismatch")
                pending = engine.cycle(
                    budget=False,
                    sampling_guard=True,
                    diagnostic_untrained=opts.get("diagnostic_untrained", False),
                )
                expected_skip = engine.last_record.get("kind") == "period_miss"
                if progress is not None:
                    progress.advance()
                inputs += 1
            elif kind == "cycle":
                if pending is None:
                    raise ValueError("replay command missing")
                for key in (
                    "target",
                    "raw_target",
                    "raw_action",
                    "input",
                    "reference",
                    "last_policy_action",
                    "kp",
                    "kd",
                ):
                    np.testing.assert_allclose(
                        pending[key], entry[key], rtol=0, atol=1e-7
                    )
                for key in ("phase", "init_count", "history_commits", "sent"):
                    if pending[key] != entry[key]:
                        raise ValueError("replay committed state mismatch: " + key)
                compared += 1
                pending = None
            elif kind == "period_miss":
                if engine is None or engine.last_record.get("kind") != "period_miss":
                    raise ValueError("recorded sampling skip did not reproduce")
                if engine.last_record["count"] != entry["count"]:
                    raise ValueError("sampling skip count mismatch")
                if not expected_skip:
                    raise ValueError("unexpected duplicate sampling skip")
                expected_skip = False
            elif kind == "fault":
                if engine is None or engine.phase != "FAULT":
                    raise ValueError(
                        "recorded native/timing/external fault is not deterministically reproducible"
                    )
                fault_seen = True
            elif kind in ("late_accept", "accepted_after_revoke"):
                raise ValueError(
                    "late native Write trace requires dedicated fault replay; refused"
                )
            elif kind == "shutdown":
                if expected_skip or (
                    engine is not None and engine.phase == "FAULT" and not fault_seen
                ):
                    raise ValueError("missing skip or fault evidence before shutdown")
                if (
                    engine is None
                    or robot.total_sent != entry["total_sent"]
                    or engine.history_commits != entry["history_commits"]
                ):
                    raise ValueError("replay shutdown count mismatch")
                footer = entry
            elif kind not in ("physics", "pressure_start", "push"):
                raise ValueError("unknown or unsupported trace record: " + str(kind))
        if (
            footer is None
            or metadata is None
            or not inputs
            or compared != robot.total_sent
        ):
            raise ValueError("incomplete trace or omitted outputs")
        if progress is not None:
            engine.phase = "SHUTDOWN"
            progress.quiescent()
        return dict(
            status="PASS",
            commands_compared=compared,
            inputs=inputs,
            network_initialized=False,
            scope="same-version numerical replay; native timing faults are refused",
        )
    finally:
        if engine is not None:
            engine.close()
