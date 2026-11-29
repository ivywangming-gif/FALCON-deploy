#!/usr/bin/env python3
"""Serial, isolated profiling of the actual deployment core, never robot topics.

Run under a Linux network namespace with only lo enabled. Each backend and its
native peer execute in fresh separate processes. The original 20 ms gate,
50 Hz pacing, original IK/ONNX, monitor, logger and whole-loop supervisor remain
active. A fault ends the session; no timing samples or retries replace it.
"""

from __future__ import annotations

import argparse
from array import array
from collections import Counter, defaultdict
import gc
import hashlib
import json
import math
import os
from pathlib import Path
import platform
import signal
import subprocess
import sys
import threading
import time
import traceback
import uuid
import zipfile

ROOT = Path(__file__).resolve().parents[1]
# multiprocessing spawn copies sys.path, not a subsequently edited PYTHONPATH.
# Direct single-backend CLI execution must find this source-only worker module.
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
PERIOD = 0.02
CASES = (
    "healthy",
    "missing",
    "crc",
    "state-loss",
    "remote-loss",
    "nan",
    "duplicate",
    "remote-invalid",
)


def write_json(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("x") as stream:
        json.dump(value, stream, indent=2, allow_nan=False)
        stream.write("\n")


def _write_double_array(stream, samples):
    """Write numeric JSON with only a small, temporary float list per chunk."""
    stream.write("[")
    for offset in range(0, len(samples), 2048):
        if offset:
            stream.write(",")
        encoded = json.dumps(
            samples[offset : offset + 2048].tolist(),
            separators=(",", ":"),
            allow_nan=False,
        )
        stream.write(encoded[1:-1])
    stream.write("]")


def retain_peer_command(commands, packet):
    """Retain an atomic string, never the native snapshot's vector containers."""
    started = time.perf_counter()
    commands.append(json.dumps(packet, separators=(",", ":"), allow_nan=False))
    return time.perf_counter() - started


def peer_gc_observer(events):
    """Independent peer observation; no GC collection or threshold changes."""
    pending = None

    def callback(phase, info):
        nonlocal pending
        if phase == "start":
            pending = (
                time.monotonic(),
                time.thread_time(),
                info["generation"],
                threading.get_ident(),
            )
        elif phase == "stop" and pending is not None:
            started, cpu, generation, thread = pending
            pending = None
            events.append(
                dict(
                    started_at=started,
                    duration_s=time.monotonic() - started,
                    thread_cpu_s=time.thread_time() - cpu,
                    generation=generation,
                    thread_id=thread,
                    collected=info.get("collected"),
                    uncollectable=info.get("uncollectable"),
                )
            )

    return callback


def write_peer_report(path, metadata, commands, arrays):
    """Peer is already closed; stream its original decoded JSON schema."""
    with Path(path).open("x", encoding="utf-8") as stream:
        stream.write(json.dumps(metadata, separators=(",", ":"), allow_nan=False)[:-1])
        for name, samples in arrays.items():
            stream.write("," + json.dumps(name) + ":")
            _write_double_array(stream, samples)
        stream.write(',"commands":[')
        for index, command in enumerate(commands):
            if index:
                stream.write(",")
            stream.write(command)
        stream.write("]}\n")


def write_profile_capture(path, report):
    """Fast, non-pickle export after resource closure, inside the existing bound.

    No rows are decoded and no percentile sorting or final JSON formatting occurs
    in the supervised child. Arrays contain raw doubles, not Python float graphs.
    """
    metadata = {k: v for k, v in report.items() if k not in ("cycles", "raw_seconds")}
    names = list(report["raw_seconds"])
    metadata["capture_storage"] = dict(
        format=1, byteorder=sys.byteorder, metric_names=names
    )
    with zipfile.ZipFile(
        path, "x", compression=zipfile.ZIP_STORED, allowZip64=True
    ) as capture:
        capture.writestr(
            "metadata.json",
            json.dumps(metadata, separators=(",", ":"), allow_nan=False),
        )
        with capture.open("cycles.jsonl", "w", force_zip64=True) as rows:
            for row in report["cycles"]:
                rows.write(row.encode("utf-8"))
                rows.write(b"\n")
        for index, name in enumerate(names):
            with capture.open(f"metric-{index}.f64", "w", force_zip64=True) as metric:
                metric.write(memoryview(report["raw_seconds"][name]))


def finish_profile_capture(capture_path, profile_path):
    """Parent-only report work; retain the historical JSON schema and all rows."""
    profile_path = Path(profile_path)
    if profile_path.exists():
        raise FileExistsError("profile evidence already exists")
    partial = profile_path.with_name(profile_path.name + ".partial")
    with zipfile.ZipFile(capture_path) as capture:
        metadata = json.loads(capture.read("metadata.json"))
        storage = metadata.pop("capture_storage")
        if storage["format"] != 1:
            raise ValueError("unknown profile capture format")
        values = {}
        for index, name in enumerate(storage["metric_names"]):
            samples = array("d")
            samples.frombytes(capture.read(f"metric-{index}.f64"))
            if storage["byteorder"] != sys.byteorder:
                samples.byteswap()
            values[name] = samples
        metadata["metrics"] = {name: stats(samples) for name, samples in values.items()}
        metadata["metrics"]["garbage_collection_pause_s"] = stats(
            event["duration_s"] for event in metadata["garbage_collection_events"]
        )
        # Raw rows are already valid JSON. Stream them verbatim rather than
        # rebuilding the 40+ nested metric lists per cycle after shutdown.
        with partial.open("x", encoding="utf-8") as stream:
            stream.write(
                json.dumps(metadata, separators=(",", ":"), allow_nan=False)[:-1]
            )
            stream.write(',"raw_seconds":{')
            for index, (name, samples) in enumerate(values.items()):
                if index:
                    stream.write(",")
                stream.write(json.dumps(name) + ":")
                # Bound temporary float containers to a small chunk; none are
                # retained in the control process or reconstructed per-row.
                _write_double_array(stream, samples)
            stream.write('},"cycles":[')
            count = 0
            with capture.open("cycles.jsonl") as rows:
                for row in rows:
                    if count:
                        stream.write(",")
                    stream.write(row.decode("utf-8").rstrip("\n"))
                    count += 1
            if count != metadata["cycle_count"]:
                raise ValueError("profile capture row count mismatch")
            stream.write("]}\n")
    partial.replace(profile_path)
    return metadata


def stats(values):
    values = sorted(float(v) for v in values if math.isfinite(v))
    if not values:
        return {
            "count": 0,
            **{k: None for k in ("p50_ms", "p95_ms", "p99_ms", "p99_9_ms", "max_ms")},
        }

    def percentile(p):
        x = (len(values) - 1) * p
        i, j = math.floor(x), math.ceil(x)
        return (values[i] + (values[j] - values[i]) * (x - i)) * 1000

    return dict(
        count=len(values),
        p50_ms=percentile(0.5),
        p95_ms=percentile(0.95),
        p99_ms=percentile(0.99),
        p99_9_ms=percentile(0.999),
        max_ms=values[-1] * 1000,
    )


def isolated_environment():
    env = dict(os.environ)
    env["PYTHONPATH"] = str(ROOT)
    env["PYTHONNOUSERSITE"] = "1"
    env["PYTHONDONTWRITEBYTECODE"] = "1"
    # Python and C++ use the same pinned official SDK DDS binary distribution.
    arch = {"arm64": "aarch64", "aarch64": "aarch64", "x86_64": "x86_64"}.get(
        platform.machine()
    )
    bundle = ROOT / "third_party/unitree_sdk2/thirdparty"
    libs = bundle / "lib" / str(arch)
    prefix = ROOT / "build" / ("profile-dds-" + str(arch))
    prefix.mkdir(parents=True, exist_ok=True)
    link = prefix / "lib"
    if link.is_symlink():
        if link.resolve() != libs.resolve():
            raise RuntimeError("DDS profile prefix points to a different SDK")
    elif link.exists():
        raise RuntimeError("profile DDS lib directory must be the pinned SDK symlink")
    else:
        link.symlink_to(libs, target_is_directory=True)
    env["CYCLONEDDS_HOME"] = str(prefix)
    env["LD_LIBRARY_PATH"] = str(libs) + os.pathsep + str(Path(sys.prefix) / "lib")
    for key in (
        "OMP_NUM_THREADS",
        "OPENBLAS_NUM_THREADS",
        "MKL_NUM_THREADS",
        "VECLIB_MAXIMUM_THREADS",
        "NUMEXPR_NUM_THREADS",
        "BLIS_NUM_THREADS",
    ):
        env[key] = "1"
    return env


class Measurements:
    def __init__(self, options):
        self.options = options
        self.values = defaultdict(lambda: array("d"))
        self.rows = []
        self.last_started_at = None
        self.outcomes = Counter()
        self.over_20ms = 0
        self.current = None
        self.undo = []
        self.feedback = []
        self.last_feedback = None
        self.state_sequence_gaps = 0
        self.local = threading.local()
        self.started = None
        self.exception = None
        self.transport = None
        self.pre_engine = None
        self.gc_events = []
        self.gc_pending = None
        self.gc_callback = self.observe_gc

    def observe_gc(self, phase, info):
        if phase == "start":
            self.gc_pending = (
                time.monotonic(),
                time.thread_time(),
                info["generation"],
                threading.get_ident(),
            )
        elif phase == "stop" and self.gc_pending is not None:
            started, cpu, generation, thread = self.gc_pending
            self.gc_pending = None
            if self.started is not None and started >= self.started:
                self.gc_events.append(
                    dict(
                        started_at=started,
                        duration_s=time.monotonic() - started,
                        thread_cpu_s=time.thread_time() - cpu,
                        generation=generation,
                        thread_id=thread,
                        collected=info.get("collected"),
                        uncollectable=info.get("uncollectable"),
                    )
                )

    def add(self, name, duration):
        if self.current is not None:
            self.values[name].append(float(duration))
            self.current.setdefault("operations", {}).setdefault(name, []).append(
                float(duration)
            )

    def patch(self, owner, name, replacement):
        original = getattr(owner, name)
        self.undo.append((owner, name, original))
        setattr(owner, name, replacement(original))

    def timer(self, name):
        def replace(original):
            def wrapped(*args, **kwargs):
                started = time.perf_counter()
                cpu_started = time.thread_time()
                try:
                    return original(*args, **kwargs)
                finally:
                    self.add(name, time.perf_counter() - started)
                    self.add(
                        name.removesuffix("_s") + "_thread_cpu_s",
                        time.thread_time() - cpu_started,
                    )

            return wrapped

        return replace

    def install(self):
        from sim2real.minimal.engine import Engine, OfflinePolicy
        from sim2real.minimal.state import StateReceiver, Watchdog
        from sim2real.minimal import protocol, sdk_backend
        from sim2real.rl_policy.loco_manip.loco_manip import LocoManipPolicy
        from sim2real.utils.arm_ik.robot_arm_ik_g1_23dof import G1_29_ArmIK_NoWrists

        self.patch(G1_29_ArmIK_NoWrists, "get_q_tau", self.timer("ik_call_s"))
        self.patch(OfflinePolicy, "_infer", self.timer("onnx_call_s"))

        def poll_wrapper(original):
            def poll(*args, **kwargs):
                wall, cpu = time.perf_counter(), time.thread_time()
                try:
                    return original(*args, **kwargs)
                finally:
                    self.pre_engine = dict(
                        started_cpu=cpu,
                        wall_s=time.perf_counter() - wall,
                        cpu_s=time.thread_time() - cpu,
                    )

            return poll

        transport = (
            sdk_backend.CppSdkTransport
            if self.options["backend"] == "cpp_sdk"
            else sdk_backend.PythonSdkTransport
        )
        self.patch(transport, "poll", poll_wrapper)

        self.patch(
            LocoManipPolicy,
            "get_current_obs_buffer_dict",
            self.timer("observation_construct_s"),
        )
        self.patch(Engine, "physical_check", self.timer("safety_physical_s"))
        self.patch(Engine, "integrity_check", self.timer("safety_integrity_s"))
        self.patch(Engine, "cancellation_check", self.timer("safety_authority_s"))
        self.patch(Watchdog, "check", self.timer("safety_watchdog_s"))
        original_snapshot = StateReceiver.snapshot

        def snapshot(receiver):
            result = original_snapshot(receiver)
            if self.current is not None and result is not None:
                identity = (result.sequence, result.received_at)
                if identity != self.last_feedback:
                    if self.last_feedback is not None:
                        self.state_sequence_gaps += max(
                            0, result.sequence - self.last_feedback[0] - 1
                        )
                        self.add(
                            "feedback_interval_s",
                            result.received_at - self.last_feedback[1],
                        )
                    self.feedback.append(
                        dict(
                            sequence=result.sequence,
                            received_at=result.received_at,
                            valid=result.valid,
                        )
                    )
                    self.last_feedback = identity
            return result

        self.patch(StateReceiver, "snapshot", lambda _: snapshot)
        if self.options["backend"] == "python_sdk":
            from unitree_sdk2py.utils.crc import CRC
            from cyclonedds.pub import DataWriter

            def crc_wrapper(original):
                def crc(instance, message):
                    if (
                        getattr(message, "__idl_typename__", "")
                        != "unitree_hg.msg.dds_.LowCmd_"
                    ):
                        return original(instance, message)
                    started = time.perf_counter()
                    try:
                        return original(instance, message)
                    finally:
                        elapsed = time.perf_counter() - started
                        self.local.command_crc = (
                            getattr(self.local, "command_crc", 0) + elapsed
                        )
                        self.add("crc_s", elapsed)

                return crc

            self.patch(CRC, "Crc", crc_wrapper)

            def build_wrapper(original):
                def build(*args, **kwargs):
                    self.local.command_crc = 0
                    started = time.perf_counter()
                    try:
                        return original(*args, **kwargs)
                    finally:
                        elapsed = time.perf_counter() - started
                        self.add(
                            "lowcmd_build_excluding_crc_s",
                            max(0, elapsed - self.local.command_crc),
                        )

                return build

            self.patch(protocol, "build_hg", build_wrapper)
            self.patch(DataWriter, "write", self.timer("sdk_raw_write_s"))
        self.patch(Engine, "cycle", self.cycle_wrapper)
        gc.callbacks.append(self.gc_callback)

    def cycle_wrapper(self, original):
        def wrapped(engine, *args, **kwargs):
            self.transport = engine.robot
            previous_receipt = getattr(engine.robot, "last_write", None)
            started = time.perf_counter()
            cpu_started = time.thread_time()
            if self.started is None:
                self.started = time.monotonic()
            previous = self.last_started_at
            self.current = row = dict(
                index=len(self.rows),
                started_at=kwargs.get("started_at", started),
                phase_before=engine.phase,
                sent_before=engine.robot.total_sent,
                commits_before=engine.history_commits,
                operations={},
            )
            self.last_started_at = row["started_at"]
            if previous is not None:
                self.add("sampling_interval_s", row["started_at"] - previous)
            try:
                result = original(engine, *args, **kwargs)
                return result
            finally:
                sampler_started = time.perf_counter()
                elapsed = time.perf_counter() - started
                thread_cpu = time.thread_time() - cpu_started
                complete = time.perf_counter() - kwargs.get("started_at", started)
                row.update(
                    phase_after=engine.phase,
                    reason=engine.reason,
                    sent=engine.robot.total_sent,
                    commits=engine.history_commits,
                    engine_call_s=elapsed,
                    engine_thread_cpu_s=thread_cpu,
                    engine_wall_minus_thread_cpu_s=max(0, elapsed - thread_cpu),
                    complete_cycle_s=complete,
                    timing=dict(engine.last_timing),
                )
                row["outcome"] = (
                    "failed"
                    if engine.phase == "FAULT"
                    else "successful"
                    if engine.history_commits > row["commits_before"]
                    else "shutdown"
                    if engine.phase == "SHUTDOWN"
                    else "skipped"
                )
                self.add("complete_cycle_s", complete)
                self.add("engine_thread_cpu_s", thread_cpu)
                self.add("engine_wall_minus_thread_cpu_s", max(0, elapsed - thread_cpu))
                if self.pre_engine is not None:
                    pre_wall = max(0, started - kwargs.get("started_at", started))
                    pre_cpu = max(0, cpu_started - self.pre_engine["started_cpu"])
                    row["pre_engine_wall_s"], row["pre_engine_thread_cpu_s"] = (
                        pre_wall,
                        pre_cpu,
                    )
                    self.add("pre_engine_wall_s", pre_wall)
                    self.add("pre_engine_thread_cpu_s", pre_cpu)
                    self.add(
                        "pre_engine_wall_minus_thread_cpu_s", max(0, pre_wall - pre_cpu)
                    )
                    self.add("transport_poll_s", self.pre_engine["wall_s"])
                    self.add("transport_poll_thread_cpu_s", self.pre_engine["cpu_s"])
                self.add(row["outcome"] + "_complete_cycle_s", complete)
                for name, value in engine.last_timing.items():
                    if isinstance(value, (int, float)) and math.isfinite(value):
                        self.add("core/" + name, value)
                if (
                    self.options["backend"] == "cpp_sdk"
                    and getattr(engine.robot, "last_write", None)
                    is not previous_receipt
                ):
                    receipt = dict(engine.robot.last_write or {})
                    row["native_receipt"] = receipt
                    for key, name in (
                        ("build_ns", "lowcmd_build_excluding_crc_s"),
                        ("crc_ns", "crc_s"),
                        ("write_ns", "sdk_raw_write_s"),
                    ):
                        if key == "write_ns":
                            if receipt.get("native_called") is True:
                                self.add(name, receipt.get(key, 0) / 1e9)
                        elif receipt.get(key, 0) > 0:
                            self.add(name, receipt[key] / 1e9)
                row["over_20ms"] = complete >= 0.02
                self.outcomes[row["outcome"]] += 1
                self.over_20ms += int(row["over_20ms"])
                encode_started = time.perf_counter()
                encoded = json.dumps(row, separators=(",", ":"), allow_nan=False)
                self.rows.append(encoded)
                self.current = None
                # These one-per-cycle arrays deliberately live outside the
                # already encoded row. Re-encoding to include the encoder's own
                # duration would add more work and still omit its last encode.
                self.values["sampler_encode_s"].append(
                    time.perf_counter() - encode_started
                )
                self.values["sampler_postprocess_s"].append(
                    time.perf_counter() - sampler_started
                )
                self.values["complete_with_sampler_s"].append(
                    time.perf_counter() - kwargs.get("started_at", started)
                )
                self.values["thread_cpu_with_sampler_s"].append(
                    time.thread_time() - cpu_started
                )

        return wrapped

    def report(self):
        if self.gc_callback in gc.callbacks:
            gc.callbacks.remove(self.gc_callback)
        from sim2real.admission import deployment_digest
        from sim2real.minimal.config import load_config

        config = load_config(self.options.get("config"))
        native = self.transport is not None and self.transport.backend == "cpp_sdk"
        loaded = {}
        maps = Path("/proc/self/maps")
        if maps.exists():
            for line in maps.read_text().splitlines():
                if "libddsc" in line and line.split()[-1].startswith("/"):
                    path = Path(line.split()[-1])
                    if path.is_file():
                        loaded[str(path.resolve())] = hashlib.sha256(
                            path.read_bytes()
                        ).hexdigest()
        return dict(
            loaded_dds_libraries=loaded,
            script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
            backend=self.options["backend"],
            requested_seconds=self.options["seconds"],
            started_monotonic=self.started,
            ended_monotonic=time.monotonic(),
            outcomes=dict(self.outcomes),
            cycle_count=len(self.rows),
            over_20ms=self.over_20ms,
            garbage_collection_events=self.gc_events,
            raw_seconds=self.values,
            cycles=self.rows,
            observed_feedback=self.feedback,
            observed_state_sequence_gaps=self.state_sequence_gaps,
            exception=self.exception,
            production_core=True,
            original_ik=True,
            original_onnx=True,
            policy_frequency_hz=50,
            cycle_budget_s=0.02,
            logger_enabled=True,
            integrity_monitor_enabled=True,
            supervisor_enabled=True,
            model_sha256=hashlib.sha256(
                Path(config["model_path"]).read_bytes()
            ).hexdigest(),
            deployment_sha256=deployment_digest(),
            native_receipts=native,
            real_robot_authorized=False,
            qualifications=dict(
                target_jetson_600s="NOT TESTED", physical_robot="NOT TESTED"
            ),
            definitions={
                "complete_cycle_s": "From production complete_start (before poll/input/logging) through the original Engine.cycle return, before profiler row encoding. Retained for comparison with earlier evidence; never the final qualification boundary.",
                "sampler": "sampler_encode_s includes JSON encoding and retaining the encoded row. sampler_postprocess_s covers wrapper postprocessing through that encoding. complete_with_sampler_s/thread_cpu_with_sampler_s include this work, except the final metric appends/return. The production whole_control_cycle_s measured after wrapper return includes all sampler work and remains the final 20ms qualification boundary. Rows are JSON strings and raw metrics are double arrays during control; the parent reconstructs the identical report schema only after supervised resource shutdown.",
                "thread_cpu": "thread_time on the policy thread; wall minus thread CPU includes descheduling, GIL/lock waits and blocking native work. It does not identify those causes separately or account for CPU consumed by other native threads.",
                "pre_engine": "Wall time from production complete_start to Engine entry; policy thread CPU starts at the immediately following transport.poll entry, excluding the few instructions between those timestamps. Poll timings are separate, not extra work or a changed gate.",
                "observation_construct_s": "Original get_current_obs_buffer_dict, including observation/history work; delegated exactly once.",
                "safety": "Physical, integrity, authority and watchdog calls timed individually. core/final_gate_s includes overlapping final checks; do not sum it with those components.",
                "lowcmd_build_excluding_crc_s": "Python full original HG construction+validation minus nested CRC. C++ receipt build_ns covers native structural validation/HG construction; Python Adapter validation remains in core/send_s. Different layer boundaries are explicit.",
                "sdk_raw_write_s": "Python DataWriter.write versus official C++ DdsWriter.Write(0), including each native boundary; local DDS acceptance only.",
                "feedback_interval_s": "Receive timestamps from distinct snapshots observed by the same Engine snapshot calls, not a claim that every DDS callback was sampled; sequence gaps are reported.",
                "failure": "Failed and skipped Engine calls remain in cycles/raw samples; fault ends sending and this session, never fills a 600s window with readonly samples.",
            },
        )

    def close(self):
        if self.gc_callback in gc.callbacks:
            gc.callbacks.remove(self.gc_callback)
        for owner, name, original in reversed(self.undo):
            setattr(owner, name, original)


def profile_worker(options, *, progress):
    """Same worker function contract and supervisor thresholds as production."""
    from sim2real.deployment import run_session

    measurements = Measurements(options)

    class ProgressObservation:
        def __getattr__(self, name):
            return getattr(progress, name)

        def ready(self):
            # One startup observation before complete_start; never disk I/O in
            # Engine.cycle. The original supervisor signal is delegated once.
            measurements.started = time.monotonic()
            Path(options["_signal"]).write_text(str(measurements.started))
            progress.ready()

    try:
        measurements.install()
        return run_session(options, progress=ProgressObservation())
    except BaseException as exc:
        measurements.exception = dict(
            type=type(exc).__name__, message=str(exc), traceback=traceback.format_exc()
        )
        raise
    finally:
        try:
            write_profile_capture(
                options["_profile"] + ".capture.zip", measurements.report()
            )
        finally:
            measurements.close()


def peer_worker(spec):
    import falcon_sdk2_native as sdk
    from sim2real.minimal.config import load_config

    config = load_config()
    peer = sdk.TestPeer("lo")
    closed = False
    stop = False

    def stopped(_signal, _frame):
        nonlocal stop
        stop = True

    signal.signal(signal.SIGTERM, stopped)
    signal.signal(signal.SIGINT, stopped)
    counts = Counter()
    intervals, commands = array("d"), []
    encode_times, loop_work = array("d"), array("d")
    gc_events = []
    gc_observer = peer_gc_observer(gc_events)
    gc_thresholds = gc.get_threshold()
    gc.callbacks.append(gc_observer)
    latest_sequence, previous, control_start = 0, None, None
    fault = None
    try:
        peer.open()
        Path(spec["ready"]).write_text("ready")
        deadline = time.monotonic()
        initial = deadline
        tick = 0
        while (
            not stop
            and not Path(spec["stop"]).exists()
            and time.monotonic() - initial < spec["maximum_seconds"]
        ):
            work_started = time.perf_counter()
            now = time.monotonic()
            if previous is not None:
                intervals.append(now - previous)
            previous = now
            if control_start is None and Path(spec["signal"]).exists():
                control_start = float(Path(spec["signal"]).read_text())
            age = -1 if control_start is None else now - control_start
            case = spec["case"]
            broken = 0.20 <= age < 0.60
            state_on = case != "missing" and not (case == "state-loss" and broken)
            remote_on = not (case == "remote-loss" and broken)
            if not (case == "duplicate" and broken):
                tick = (tick + 20) % 2**32
            q = list(config["DEFAULT_DOF_ANGLES"])
            if case == "nan" and broken:
                q[7] = float("nan")
            if state_on:
                accepted = peer.publish_state(
                    dict(q=q, tick=tick, mode_machine=5), case == "crc"
                )
                counts["state_local_accept" if accepted else "state_rejected"] += 1
            axes = (
                [float("nan"), 0, 0, 0]
                if case == "remote-invalid" and broken
                else [0, 0, 0, 0]
            )
            if remote_on:
                accepted = peer.publish_remote(dict(axes=axes, keys=0))
                counts["remote_local_accept" if accepted else "remote_rejected"] += 1
            received = peer.command_snapshot()
            if received["sequence"] != latest_sequence:
                latest_sequence = received["sequence"]
                encode_times.append(
                    retain_peer_command(commands, dict(time=now, age=age, **received))
                )
            loop_work.append(time.perf_counter() - work_started)
            deadline += PERIOD
            late = time.monotonic() - deadline
            if late >= 0:
                n = int(late / PERIOD) + 1
                deadline += n * PERIOD
                counts["skipped_periods"] += n
            time.sleep(max(0, deadline - time.monotonic()))
    except BaseException as exc:
        fault = dict(
            type=type(exc).__name__, message=str(exc), traceback=traceback.format_exc()
        )
    finally:
        try:
            peer.close()
            peer.close()
            closed = True
        except Exception as exc:
            fault = dict(type=type(exc).__name__, message=str(exc))
        if gc_observer in gc.callbacks:
            gc.callbacks.remove(gc_observer)
        write_peer_report(
            spec["report"],
            dict(
                case=spec["case"],
                counts=dict(counts),
                native_build=sdk.build_info(),
                closed=closed,
                error=fault,
                received_sequence=latest_sequence,
                feedback_publish_interval=stats(intervals),
                sampler_metrics=dict(
                    command_encode_s=stats(encode_times),
                    loop_work_s=stats(loop_work),
                    garbage_collection_pause_s=stats(
                        event["duration_s"] for event in gc_events
                    ),
                ),
                garbage_collection_events=gc_events,
                gc_enabled=gc.isenabled(),
                gc_thresholds=list(gc.get_threshold()),
                gc_thresholds_unchanged=gc_thresholds == gc.get_threshold(),
                sampler_definition=(
                    "Atomic JSON command strings and double arrays are retained. "
                    "Encoding occurs before pacing and is included in loop work "
                    "and subsequent actual loop-start intervals. Intervals mark "
                    "loop starts, not exact publish instants; loop work excludes "
                    "pacing and sleep. No GC or pacing "
                    "threshold is changed; final report work follows peer.close."
                ),
                native_actual_peer=True,
                fixed_state=True,
                command_following=False,
                control_start=control_start,
                standard_robot_topics_used=False,
                interface="lo",
                domain=177,
                real_robot_authorized=False,
            ),
            commands,
            dict(
                raw_interval_s=intervals,
                raw_sampler_encode_s=encode_times,
                raw_loop_work_s=loop_work,
            ),
        )
    return 0 if fault is None else 1


def lifecycle_script(seconds):
    if seconds < 14.6:
        raise ValueError("lifecycle scenario requires at least 14.6 seconds")
    return [
        dict(at=0.02, kind="initialize"),
        dict(at=11.1, kind="policy"),
        dict(at=11.6, kind="stand", value=True),
        dict(at=11.8, kind="velocity", value=[0.1, 0, 0]),
        dict(at=12.2, kind="pause"),
        dict(at=12.8, kind="stand", value=True),
        dict(at=13.0, kind="velocity", value=[0.1, 0, 0]),
        dict(at=13.5, kind="pause"),
    ]


def run_backend(backend, seconds, output, label, *, case="healthy", scenario="hold"):
    from sim2real.minimal.supervisor import run_supervised

    if platform.system() != "Linux":
        raise RuntimeError("actual native production profiling requires Linux")
    output = Path(output).resolve()
    output.mkdir(parents=True, exist_ok=True)
    prefix = output / label
    paths = {
        kind: str(prefix) + suffix
        for kind, suffix in dict(
            ready=".peer-ready",
            stop=".peer-stop",
            signal=".control-start",
            peer=".peer.json",
            spec=".peer-spec.json",
            profile=".profile.json",
            capture=".profile.json.capture.zip",
            partial=".profile.json.partial",
            summary=".summary.json",
            peerlog=".peer.log",
            script=".inputs.json",
        ).items()
    }
    if any(Path(path).exists() for path in paths.values()):
        raise FileExistsError("profile label already exists")
    spec = dict(
        case=case,
        ready=paths["ready"],
        stop=paths["stop"],
        signal=paths["signal"],
        report=paths["peer"],
        maximum_seconds=seconds + 45,
    )
    write_json(paths["spec"], spec)
    inputs = lifecycle_script(seconds) if scenario == "lifecycle" else []
    write_json(paths["script"], inputs)
    options = dict(
        mode="sdk-test",
        backend=backend,
        seconds=seconds,
        input_script=paths["script"],
        output_dir=str(output),
        label=label + "-trace",
        _profile=paths["profile"],
        _signal=paths["signal"],
    )
    env = isolated_environment()
    # run_backend itself executes in a fresh CLI process per backend; setting the
    # environment precedes importing any SDK. Peer is always another process.
    os.environ.update(env)
    report = dict(
        backend=backend,
        case=case,
        scenario=scenario,
        requested_seconds=seconds,
        interface="lo",
        domain=177,
        real_robot_authorized=False,
        same_dds_bundle=env["CYCLONEDDS_HOME"],
        python=sys.executable,
        platform=platform.platform(),
        supervisor=None,
        peer_exit=None,
    )
    with Path(paths["peerlog"]).open("x") as log:
        peer = subprocess.Popen(
            [
                sys.executable,
                str(Path(__file__).resolve()),
                "--peer-worker",
                paths["spec"],
            ],
            cwd=ROOT,
            env=env,
            stdout=log,
            stderr=subprocess.STDOUT,
        )
        try:
            limit = time.monotonic() + 10
            while not Path(paths["ready"]).exists():
                if peer.poll() is not None:
                    raise RuntimeError(
                        "native peer exited before readiness; see " + paths["peerlog"]
                    )
                if time.monotonic() >= limit:
                    raise TimeoutError("native peer startup timeout")
                time.sleep(0.01)
            report["supervisor"] = run_supervised(
                "scripts.profile_production",
                "profile_worker",
                args=(options,),
                startup_timeout=30,
                stall_timeout=0.1,
            )
            # Continue synthetic feedback briefly after worker closure, including
            # recovery from injected gaps. A closed session cannot resume motion.
            time.sleep(0.7 if case != "healthy" else 0.06)
        except BaseException as exc:
            report["error"] = dict(
                type=type(exc).__name__,
                message=str(exc),
                traceback=traceback.format_exc(),
            )
        finally:
            Path(paths["stop"]).touch(exist_ok=False)
            try:
                report["peer_exit"] = peer.wait(timeout=3)
            except subprocess.TimeoutExpired:
                peer.terminate()
                try:
                    report["peer_exit"] = peer.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    peer.kill()
                    report["peer_exit"] = peer.wait(timeout=2)
    report["artifacts"] = dict(
        profile=paths["profile"],
        capture=paths["capture"],
        peer=paths["peer"],
        trace=str(output / (label + "-trace.jsonl")),
    )
    report["profile_export_complete"] = False
    # The original supervisor has already reaped the production worker and the
    # peer is closed. Sorting/formatting cannot extend motion or its existing
    # cleanup deadline; an export failure never changes a supervised failure.
    if Path(paths["capture"]).exists():
        try:
            finish_profile_capture(paths["capture"], paths["profile"])
            report["profile_export_complete"] = True
        except Exception as exc:
            report["profile_export_error"] = dict(
                type=type(exc).__name__, message=str(exc)
            )
    for name, path in (("profile", paths["profile"]), ("peer", paths["peer"])):
        if Path(path).exists():
            try:
                loaded = json.loads(Path(path).read_text())
            except Exception as exc:
                report[name + "_export_error"] = dict(
                    type=type(exc).__name__, message=str(exc)
                )
                if name == "profile":
                    report["profile_export_complete"] = False
                continue
            excluded = (
                {"raw_seconds", "cycles", "observed_feedback"}
                if name == "profile"
                else {
                    "commands",
                    "raw_interval_s",
                    "raw_sampler_encode_s",
                    "raw_loop_work_s",
                }
            )
            report[name] = {
                key: value for key, value in loaded.items() if key not in excluded
            }
    result = (report.get("supervisor") or {}).get("result") or {}
    required_phases = (
        ("HOLD", "INITIALIZING", "READY", "ACTIVE")
        if scenario == "lifecycle"
        else ("HOLD",)
    )
    report["control_workflow_completed"] = bool(
        all(result.get("phases", {}).get(phase, 0) > 0 for phase in required_phases)
        and result.get("inputs_applied", 0) == len(inputs)
    )
    report["functional_window_complete"] = bool(
        (report.get("supervisor") or {}).get("status") == "COMPLETED"
        and (report.get("supervisor") or {}).get("child_exitcode") == 0
        and (report.get("supervisor") or {}).get("child_alive") is False
        and report.get("peer_exit") == 0
        and report.get("peer", {}).get("closed") is True
        and report.get("peer", {}).get("error") is None
        and result.get("status") == "PASS"
        and report["profile_export_complete"]
        and not report.get("profile_export_error")
        and report.get("profile", {}).get("exception") is None
        and result.get("failed_cycles") == 0
        and report["control_workflow_completed"]
        and (
            report.get("profile", {}).get("ended_monotonic", 0)
            - report.get("profile", {}).get("started_monotonic", 0)
        )
        >= seconds
    )
    # Preserve C's separate functional, compute and strict-period standards.
    # status PASS is not real-time qualification, and no tolerance is added.
    whole = result.get("timing", {}).get("whole_control_cycle_s", {})
    actual_period = result.get("timing", {}).get("actual_period_s", {})
    report["compute_deadline_qualified"] = bool(
        whole.get("count", 0) > 0
        and whole.get("max_s", float("inf")) <= 0.02
        and report.get("profile", {}).get("over_20ms", 1) == 0
    )
    report["strict_50hz_period_qualified"] = bool(
        actual_period.get("count", 0) > 0
        and actual_period.get("max_s", float("inf")) <= 0.02
    )
    report["no_skipped_cycles"] = bool(
        result.get("cycles", 0) > 0
        and result.get("skipped_periods", 1) == 0
        and result.get("skipped_cycles", 1) == 0
        and report.get("profile", {}).get("outcomes", {}).get("skipped", 0) == 0
    )
    report["passed_full_window"] = report["functional_window_complete"]
    report["continuous_600s_qualified"] = bool(
        seconds >= 600
        and report["functional_window_complete"]
        and report["compute_deadline_qualified"]
        and report["strict_50hz_period_qualified"]
        and report["no_skipped_cycles"]
    )
    report["continuous_600s_scope"] = (
        "PASS_IN_THIS_ISOLATED_ENVIRONMENT"
        if report["continuous_600s_qualified"]
        else "NOT_MET"
        if seconds >= 600
        else "NOT_A_600S_TEST"
    )
    report["target_jetson_600s"] = "NOT TESTED"
    write_json(paths["summary"], report)
    return report


def layout_case(output):
    """Native official HG ABI against actual Python IDL/CRC, no DDS creation."""
    import struct
    import numpy as np
    import falcon_sdk2_native as sdk
    from sim2real.minimal.config import load_config
    from sim2real.minimal.protocol import build_hg
    from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_
    from unitree_sdk2py.utils.crc import CRC

    config = load_config()
    q = np.array(config["DEFAULT_DOF_ANGLES"]) + np.arange(1, 30) * 0.0001
    assert len(set(q.tolist())) == 29
    message = build_hg(config, q, 5)
    packed = bytearray(struct.pack("<BB2x", message.mode_pr, message.mode_machine))
    for m in message.motor_cmd:
        packed.extend(
            struct.pack("<B3x5fI", m.mode, m.q, m.dq, m.tau, m.kp, m.kd, m.reserve)
        )
    packed.extend(struct.pack("<5I", *message.reserve, message.crc))
    native = sdk.command_layout_bytes(
        q.tolist(), [0.0] * 29, config["MOTOR_KP"], config["MOTOR_KD"], [0.0] * 29, 5, 0
    )
    assert native == bytes(packed)
    decoded = LowCmd_.deserialize(message.serialize())
    assert decoded.serialize() == message.serialize()
    assert CRC().Crc(decoded) == decoded.crc
    assert len(native) == 1004 and len(decoded.motor_cmd) == 35
    assert all(
        m.mode == 0 and m.q == m.dq == m.kp == m.kd == m.tau == 0
        for m in decoded.motor_cmd[29:]
    )
    report = dict(
        status="PASS",
        native_build=sdk.build_info(),
        native_layout_bytes=len(native),
        motor_count=29,
        slot_count=35,
        distinct_targets=29,
        byte_equal=True,
        python_crc=message.crc,
        native_crc=struct.unpack("<I", native[-4:])[0],
        cdr_roundtrip=True,
        spares_zero=True,
        dds_initialized=False,
        payload_sha256=hashlib.sha256(native).hexdigest(),
    )
    write_json(output, report)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--backend", choices=("both", "cpp_sdk", "python_sdk"), default="both"
    )
    parser.add_argument("--seconds", type=float, default=30)
    parser.add_argument("--pressure", action="store_true", help="reuse existing two CPU workers and 128MiB memory worker")
    parser.add_argument(
        "--output-dir", type=Path, default=ROOT / "evidence/production-profile"
    )
    parser.add_argument("--label", default="profile-" + uuid.uuid4().hex[:8])
    parser.add_argument("--scenario", choices=("hold", "lifecycle"), default="hold")
    parser.add_argument("--case", choices=CASES, default="healthy")
    parser.add_argument("--peer-worker", type=Path, help=argparse.SUPPRESS)
    parser.add_argument("--layout-case", type=Path, help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.peer_worker:
        return peer_worker(json.loads(args.peer_worker.read_text()))
    if args.layout_case:
        os.environ.update(isolated_environment())
        print(json.dumps(layout_case(args.layout_case)))
        return 0
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error("seconds must be finite and positive")
    if not args.label.replace("-", "").replace("_", "").isalnum():
        parser.error("label must use letters/digits/_/-")
    # The coordinator never imports an SDK. Each actual backend CLI process is
    # fresh, even when both are requested, and runs strictly after its predecessor.
    if args.backend == "both":
        summaries = []
        for backend in ("python_sdk", "cpp_sdk"):
            label = args.label + "-" + backend
            child = subprocess.run(
                [
                    sys.executable,
                    str(Path(__file__).resolve()),
                    "--backend",
                    backend,
                    "--seconds",
                    str(args.seconds),
                    "--output-dir",
                    str(args.output_dir),
                    "--label",
                    label,
                    "--scenario",
                    args.scenario,
                    *(["--pressure"] if args.pressure else []),
                    "--case",
                    args.case,
                ],
                env=isolated_environment(),
                cwd=ROOT,
            )
            summary_path = args.output_dir / (label + ".summary.json")
            actual = (
                json.loads(summary_path.read_text()) if summary_path.exists() else {}
            )
            summaries.append(
                dict(
                    backend=backend,
                    exitcode=child.returncode,
                    passed_full_window=actual.get("passed_full_window", False),
                    control_workflow_completed=actual.get(
                        "control_workflow_completed", False
                    ),
                    summary=str(summary_path),
                    model_sha256=actual.get("profile", {}).get("model_sha256"),
                    config_sha256=(
                        actual.get("supervisor", {}).get("result") or {}
                    ).get("config_sha256"),
                    deployment_sha256=actual.get("profile", {}).get(
                        "deployment_sha256"
                    ),
                    original_ik=actual.get("profile", {}).get("original_ik", False),
                    input_script_sha256=hashlib.sha256(
                        (args.output_dir / (label + ".inputs.json")).read_bytes()
                    ).hexdigest()
                    if (args.output_dir / (label + ".inputs.json")).exists()
                    else None,
                )
            )
        write_json(
            args.output_dir / (args.label + ".comparison.json"),
            dict(
                runs=summaries,
                same_model=all(s["model_sha256"] for s in summaries)
                and len({s["model_sha256"] for s in summaries}) == 1,
                same_config=all(s["config_sha256"] for s in summaries)
                and len({s["config_sha256"] for s in summaries}) == 1,
                same_deployment=all(s["deployment_sha256"] for s in summaries)
                and len({s["deployment_sha256"] for s in summaries}) == 1,
                same_ik=all(s["original_ik"] for s in summaries),
                same_input_script=all(s["input_script_sha256"] for s in summaries)
                and len({s["input_script_sha256"] for s in summaries}) == 1,
                same_frequency_hz=50,
                serial_fresh_processes=True,
                both_completed_workflow=all(
                    s["control_workflow_completed"] for s in summaries
                ),
                performance_claim="Inspect full distributions and all failed/skipped cycles; no target Jetson qualification.",
            ),
        )
        return 0 if all(s["exitcode"] == 0 for s in summaries) else 1
    pressure = None
    if args.pressure:
        from sim2real.minimal.runner import Pressure

        pressure = Pressure()
    try:
        report = run_backend(
            args.backend, args.seconds, args.output_dir, args.label,
            case=args.case, scenario=args.scenario,
        )
    finally:
        if pressure is not None:
            write_json(args.output_dir / (args.label + ".pressure.json"), pressure.close())
    print(
        json.dumps(
            {
                key: report[key]
                for key in (
                    "backend",
                    "requested_seconds",
                    "functional_window_complete",
                    "compute_deadline_qualified",
                    "strict_50hz_period_qualified",
                    "no_skipped_cycles",
                    "continuous_600s_scope",
                )
            },
            indent=2,
        )
    )
    return (
        0
        if (
            report["continuous_600s_qualified"]
            if args.seconds >= 600
            else report["functional_window_complete"]
        )
        else 1
    )


if __name__ == "__main__":
    raise SystemExit(main())
