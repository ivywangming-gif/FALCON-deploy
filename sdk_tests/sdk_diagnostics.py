"""Serial, fresh-process SDK comparison; fixed loopback, never a robot/plant.

Run each side separately with the same interpreter/environment for >=30 seconds.
This compares the legacy Python Write boundary and the bounded Python adapter
within the selected project source root; it is not the C++ comparison.
Engine uses its real original IK/ONNX and unchanged 20ms budget in HOLD. A FAULT
ends all command sends permanently; the remaining window only reads snapshots
and constructs/checksums messages. This script has no command queue or retry.
"""

from __future__ import annotations

import argparse
from collections import defaultdict
import hashlib
import importlib
import importlib.metadata
import json
import math
import os
from pathlib import Path
import platform
import sys
import threading
import time
import traceback


ROOT = Path(__file__).resolve().parents[1]
PREFIX = Path(os.environ.get("FALCON_LOCAL_PREFIX", ROOT / ".local")) / "cyclonedds"
CHANNEL_SHA256 = "8a58eea2bc6bb8792e5b5fa76949407bd8c2ef8af07172d1a3a465bcc544e247"
STATE_TOPIC = "rt/falcon_round2/lowstate"
COMMAND_TOPIC = "rt/falcon_round2/lowcmd"
WIRELESS_TOPIC = "rt/falcon_round2/wirelesscontroller"
PERIOD = 0.02


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def stats(values):
    values = sorted(values)
    if not values:
        return dict(count=0, p50_ms=None, p95_ms=None, p99_ms=None, max_ms=None)

    def percentile(fraction):
        position = (len(values) - 1) * fraction
        low, high = math.floor(position), math.ceil(position)
        return (values[low] + (values[high] - values[low]) * (position - low)) * 1000

    return dict(
        count=len(values),
        p50_ms=percentile(0.50),
        p95_ms=percentile(0.95),
        p99_ms=percentile(0.99),
        max_ms=values[-1] * 1000,
    )


class Measurements:
    def __init__(self):
        self.local = threading.local()
        self.lock = threading.Lock()
        self.samples = defaultdict(list)
        self.callbacks = []
        self.command_callbacks = []
        self.errors = []
        self.start = self.end = None

    def in_window(self, stamp):
        return self.start is not None and self.start <= stamp < self.end

    def add(self, operation, seconds, *, scope=None):
        stamp = time.monotonic()
        if not self.in_window(stamp):
            return
        scope = scope or getattr(self.local, "scope", "other")
        with self.lock:
            self.samples[scope + "/" + operation].append(float(seconds))

    def callback(self, stamp, elapsed, *, command=False):
        if self.in_window(stamp):
            with self.lock:
                target = self.command_callbacks if command else self.callbacks
                target.append((stamp, elapsed))

    def install(self, protocol, crc_class, receiver):
        """Transparent wrappers delegate exactly once; no modified HG formula."""
        old_build, old_crc, old_snapshot = (
            protocol.build_hg,
            crc_class.Crc,
            receiver.snapshot,
        )

        def crc(instance, message, *args, **kwargs):
            if not getattr(self.local, "inside_build", False):
                return old_crc(instance, message, *args, **kwargs)
            started = time.perf_counter()
            try:
                return old_crc(instance, message, *args, **kwargs)
            finally:
                elapsed = time.perf_counter() - started
                self.local.crc_seconds += elapsed
                self.add("command_crc", elapsed)

        def build(*args, **kwargs):
            started = time.perf_counter()
            self.local.inside_build = True
            self.local.crc_seconds = 0.0
            try:
                return old_build(*args, **kwargs)
            finally:
                elapsed = time.perf_counter() - started
                crc_seconds = self.local.crc_seconds
                self.local.inside_build = False
                self.add("lowcmd_build_including_crc", elapsed)
                self.add("lowcmd_build_excluding_crc", max(0.0, elapsed - crc_seconds))

        def snapshot():
            started = time.perf_counter()
            try:
                return old_snapshot()
            finally:
                self.add("state_snapshot_read", time.perf_counter() - started)

        protocol.build_hg, crc_class.Crc, receiver.snapshot = build, crc, snapshot

        def restore():
            protocol.build_hg, crc_class.Crc, receiver.snapshot = (
                old_build,
                old_crc,
                old_snapshot,
            )

        return restore

    def wrap_write(self, method):
        def write(*args, **kwargs):
            started = time.perf_counter()
            try:
                return method(*args, **kwargs)
            finally:
                self.add("sdk_write_boundary", time.perf_counter() - started)

        return write

    def report(self):
        with self.lock:
            raw = {key: list(value) for key, value in self.samples.items()}
            callbacks = list(self.callbacks)
            command_callbacks = list(self.command_callbacks)
        intervals = [
            b[0] - a[0] for a, b in zip(callbacks, callbacks[1:], strict=False)
        ]
        return dict(
            statistics={key: stats(value) for key, value in raw.items()},
            state_callback_interval=stats(intervals),
            state_callback_duration=stats([row[1] for row in callbacks]),
            command_callback_duration=stats([row[1] for row in command_callbacks]),
            raw_operation_seconds=raw,
            state_callbacks_monotonic_and_seconds=callbacks,
            state_callback_intervals_seconds=intervals,
            command_callbacks_monotonic_and_seconds=command_callbacks,
        )


def legacy_match_count(publisher):
    # Pinned, source-verified layout; read-only startup inspection, no Write.
    channel = publisher._ChannelPublisher__channel
    return channel._Channel__writer._Writer__publication_matched_count


def before_transport(config, modules, measurements):
    channel, hg, crc = modules.channel, modules.hg, modules.crc

    class BeforeTransport:
        mode = "loopback-dds"

        def __init__(self):
            self.receiver = modules.state.StateReceiver(config)
            self.total_sent = self.state_received = 0
            self.last_accepted_target = None
            self.control_confirmed = False
            self.closed = False
            self.crc = crc.CRC()
            self.command_pub = channel.ChannelPublisher(COMMAND_TOPIC, hg.LowCmd_)
            self.command_pub.Init()
            self.command_pub.Write = measurements.wrap_write(self.command_pub.Write)
            self.state_sub = channel.ChannelSubscriber(STATE_TOPIC, hg.LowState_)
            self.state_sub.Init(self.on_state, 1)
            self.wireless_sub = channel.ChannelSubscriber(
                WIRELESS_TOPIC, modules.wireless
            )
            self.wireless_sub.Init(lambda _message: None, 1)

        def on_state(self, message):
            stamp, started = time.monotonic(), time.perf_counter()
            try:
                self.state_received += 1
                self.receiver.ingest_hg(message, self.crc)
            finally:
                measurements.callback(stamp, time.perf_counter() - started)

        def wait_ready(self, timeout=2.0):
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                if legacy_match_count(self.command_pub) > 0:
                    self.control_confirmed = True
                    return True
                time.sleep(0.002)
            return False

        def send(self, target, snapshot):
            if self.closed or not self.control_confirmed:
                return False
            message = modules.protocol.build_hg(config, target, snapshot.mode_machine)
            accepted = self.command_pub.Write(message, 0.01)
            if accepted is True:
                self.total_sent += 1
                self.last_accepted_target = modules.np.array(
                    [message.motor_cmd[m].q for m in config["JOINT2MOTOR"]]
                )
            return accepted

        def close(self):
            if self.closed:
                return
            self.closed, self.control_confirmed = True, False
            errors = []
            for resource in (self.command_pub, self.state_sub, self.wireless_sub):
                try:
                    resource.Close()
                except Exception as exc:
                    errors.append(repr(exc))
            self.receiver.close()
            if errors:
                raise RuntimeError("before cleanup: " + "; ".join(errors))

    return BeforeTransport()


def after_transport(config, modules, measurements):
    backend = importlib.import_module("sim2real.minimal.sdk_backend")

    class MeasuredPythonSdkTransport(backend.PythonSdkTransport):
        def _on_state(self, message):
            stamp, started = time.monotonic(), time.perf_counter()
            try:
                return super()._on_state(message)
            finally:
                measurements.callback(stamp, time.perf_counter() - started)

    robot = MeasuredPythonSdkTransport(config)
    robot.command_pub.write = measurements.wrap_write(robot.command_pub.write)
    return robot


class ConstantFeedback:
    """Independent 20ms SDK test source; never follows received commands."""

    def __init__(self, config, modules):
        self.config, self.modules = config, modules
        self.publisher = modules.channel.ChannelPublisher(
            STATE_TOPIC, modules.hg.LowState_
        )
        self.publisher.Init()
        self.stop_event = threading.Event()
        self.thread = None
        self.sent = self.skipped_slots = 0
        self.errors = []
        self.crc = modules.crc.CRC()

    def start(self):
        if self.thread is not None:
            raise RuntimeError("feedback cannot restart")

        def loop():
            deadline = time.monotonic()
            while not self.stop_event.is_set():
                try:
                    message = self.modules.default.unitree_hg_msg_dds__LowState_()
                    message.mode_machine, message.mode_pr = 5, 0
                    message.tick = ((self.sent + 1) * 20) % 2**32
                    message.imu_state.quaternion[:] = [1.0, 0.0, 0.0, 0.0]
                    message.imu_state.gyroscope[:] = [0.0, 0.0, 0.0]
                    message.imu_state.accelerometer[:] = [0.0, 0.0, 0.0]
                    for joint, motor in enumerate(self.config["JOINT2MOTOR"]):
                        message.motor_state[motor].q = float(
                            self.config["DEFAULT_DOF_ANGLES"][joint]
                        )
                    message.crc = self.crc.Crc(message)
                    if self.publisher.Write(message, 0.01) is not True:
                        raise OSError("constant test feedback Write rejected")
                    self.sent += 1
                except Exception as exc:
                    self.errors.append(type(exc).__name__ + ": " + str(exc))
                    return
                deadline += PERIOD
                now = time.monotonic()
                if now > deadline:
                    skipped = math.floor((now - deadline) / PERIOD) + 1
                    self.skipped_slots += skipped
                    deadline += skipped * PERIOD
                self.stop_event.wait(max(0.0, deadline - time.monotonic()))

        self.thread = threading.Thread(
            target=loop, name="sdk-constant-state", daemon=True
        )
        self.thread.start()

    def close(self):
        self.stop_event.set()
        if self.thread is not None:
            self.thread.join(timeout=1.0)
            if self.thread.is_alive():
                raise RuntimeError("feedback thread did not stop")
        self.publisher.Close()


def load_modules(args):
    from types import SimpleNamespace

    if any(name == "sim2real" or name.startswith("sim2real.") for name in sys.modules):
        raise RuntimeError("fresh process required; sim2real already imported")
    sys.dont_write_bytecode = True  # including C/A and installed SDK imports
    os.environ["PYTHONDONTWRITEBYTECODE"] = "1"
    if PREFIX.is_dir():
        os.environ.setdefault("CYCLONEDDS_HOME", str(PREFIX))
    sys.path.insert(0, str(args.source_root))
    result = SimpleNamespace()
    for attribute, module in (
        ("np", "numpy"),
        ("config", "sim2real.minimal.config"),
        ("engine", "sim2real.minimal.engine"),
        ("protocol", "sim2real.minimal.protocol"),
        ("state", "sim2real.minimal.state"),
        ("channel", "unitree_sdk2py.core.channel"),
        ("hg", "unitree_sdk2py.idl.unitree_hg.msg.dds_"),
        ("default", "unitree_sdk2py.idl.default"),
        ("crc", "unitree_sdk2py.utils.crc"),
    ):
        setattr(result, attribute, importlib.import_module(module))
    result.wireless = importlib.import_module(
        "unitree_sdk2py.idl.unitree_go.msg.dds_"
    ).WirelessController_
    if sha(result.channel.__file__) != CHANNEL_SHA256:
        raise RuntimeError("unreviewed SDK channel source")
    for name in ("config", "engine", "protocol", "state"):
        path = Path(getattr(result, name).__file__).resolve()
        if not path.is_relative_to(args.source_root):
            raise RuntimeError("mixed source roots: " + str(path))
    if (
        result.protocol.SIM_DOMAIN,
        result.protocol.SIM_STATE_TOPIC,
        result.protocol.SIM_COMMAND_TOPIC,
    ) != (177, STATE_TOPIC, COMMAND_TOPIC):
        raise RuntimeError("fixed loopback domain/topics changed")
    return result


def run(args, report):
    modules = load_modules(args)
    measurements = Measurements()
    config = modules.config.load_config()
    resources, restore = [], None
    robot = engine = feedback = None
    try:
        # Cooperative locks only: the caller must still serialize every DDS job.
        resources.append(modules.protocol.SingleInstance())
        resources.append(
            modules.protocol.SingleInstance("falcon-round2-engine-dds-177")
        )
        if args.backend == "before":
            interface = modules.protocol.initialize_loopback()
            robot = before_transport(config, modules, measurements)
        else:
            robot = after_transport(config, modules, measurements)
            interface = robot.interface
        if interface not in ("lo0", "lo"):
            raise PermissionError("loopback only")
        resources.append(robot)
        command_crc = modules.crc.CRC()

        def on_command(message):
            stamp, started = time.monotonic(), time.perf_counter()
            try:
                if command_crc.Crc(message) != message.crc:
                    raise ValueError("test command CRC mismatch")
                modules.protocol.validate_hg(config, message, 5)
            except Exception as exc:
                measurements.errors.append("command callback: " + repr(exc))
            finally:
                measurements.callback(
                    stamp, time.perf_counter() - started, command=True
                )

        peer = modules.channel.ChannelSubscriber(COMMAND_TOPIC, modules.hg.LowCmd_)
        peer.Init(on_command, 1)
        resources.append(peer)
        feedback = ConstantFeedback(config, modules)
        resources.append(feedback)
        engine = modules.engine.Engine(config, robot, original_ik=True)
        restore = measurements.install(
            modules.protocol, modules.crc.CRC, robot.receiver
        )
        if not robot.wait_ready(2.0):
            raise RuntimeError("command subscriber did not match during startup")
        if legacy_match_count(feedback.publisher) <= 0:
            raise RuntimeError("state subscriber did not match during startup")
        feedback.start()
        ready_deadline = time.monotonic() + 2.0
        while time.monotonic() < ready_deadline:
            state = robot.receiver.snapshot()
            if state is not None and state.valid:
                break
            time.sleep(0.002)
        else:
            raise RuntimeError("no valid constant HG test state")
        engine.authorize_offline()
        if engine.phase != "HOLD":
            raise RuntimeError("normal authorization did not enter HOLD")
        report.update(
            interface=interface,
            engine_original_ik=True,
            engine_collision_guard=engine.collision_check,
            engine_budget_enabled=True,
            first_state_sequence=state.sequence,
            write_boundary="SDK ChannelPublisher.Write(message,.01)"
            if args.backend == "before"
            else "PythonSdkTransport.command_pub.write(message,deadline=...)",
            environment=dict(
                python=sys.executable,
                python_version=sys.version,
                platform=platform.platform(),
                CYCLONEDDS_HOME=os.environ.get("CYCLONEDDS_HOME"),
                DYLD_LIBRARY_PATH=os.environ.get("DYLD_LIBRARY_PATH"),
                thread_environment={
                    key: os.environ.get(key)
                    for key in (
                        "OMP_NUM_THREADS",
                        "OPENBLAS_NUM_THREADS",
                        "MKL_NUM_THREADS",
                        "VECLIB_MAXIMUM_THREADS",
                        "NUMEXPR_NUM_THREADS",
                    )
                },
                versions={
                    name: importlib.metadata.version(name)
                    for name in (
                        "numpy",
                        "onnxruntime",
                        "casadi",
                        "cyclonedds",
                        "unitree_sdk2py",
                    )
                },
                channel_file=modules.channel.__file__,
                channel_sha256=sha(modules.channel.__file__),
                native_library_sha256={
                    str(path): sha(path)
                    for path in sorted((PREFIX / "lib").glob("libddsc.*"))
                    if path.is_file()
                },
            ),
            source_hashes={
                str(path.relative_to(args.source_root)): sha(path)
                for path in (
                    Path(modules.engine.__file__),
                    Path(modules.protocol.__file__),
                    Path(modules.state.__file__),
                    args.source_root / "sim2real/models/falcon/g1_29dof.onnx",
                )
            },
        )
        if args.backend == "after":
            backend_path = Path(
                importlib.import_module("sim2real.minimal.sdk_backend").__file__
            )
            report["source_hashes"][str(backend_path.relative_to(args.source_root))] = (
                sha(backend_path)
            )
            report["actual_command_writer_qos"] = robot.command_pub.actual_qos
        else:
            raw_writer = robot.command_pub._ChannelPublisher__channel._Channel__writer._Writer__writer
            report["actual_command_writer_qos"] = raw_writer.get_qos().asdict()
        start = time.monotonic()
        measurements.start, measurements.end = start, start + args.seconds
        report["measurement_monotonic_start"] = start
        report["feedback_published_before_window"] = feedback.sent
        deadline, rows, fault, skipped_slots = start, [], None, 0
        while time.monotonic() < measurements.end:
            now = time.monotonic()
            if now < deadline:
                time.sleep(min(deadline - now, max(0.0, measurements.end - now)))
                continue
            if now >= measurements.end:
                break
            phase_before = engine.phase
            sent_before, commits_before = robot.total_sent, engine.history_commits
            started = time.perf_counter()
            record = None
            if phase_before not in ("FAULT", "SHUTDOWN"):
                measurements.local.scope = "engine-" + phase_before
                try:
                    # Full budget starts before ordinary neutral-input parsing.
                    engine.input.remote(0, [0.0, 0.0, 0.0], time.monotonic())
                    record = engine.cycle(budget=True, started_at=started)
                except Exception as exc:
                    engine.fault(
                        "diagnostic input: " + type(exc).__name__ + ": " + str(exc)
                    )
                elapsed = time.perf_counter() - started
                measurements.add("complete_engine_cycle", elapsed)
                result_scope = (
                    "successful-engine-cycle"
                    if record is not None and engine.phase == "HOLD"
                    else "faulting-engine-cycle"
                    if engine.phase == "FAULT"
                    else "incomplete-engine-cycle"
                )
                measurements.add("complete_engine_cycle", elapsed, scope=result_scope)
            else:
                measurements.local.scope = "post-fault-readonly"
                state = robot.receiver.snapshot()
                if state is not None and state.valid:
                    modules.protocol.build_hg(
                        config, config["DEFAULT_DOF_ANGLES"], state.mode_machine
                    )
                elapsed = time.perf_counter() - started
                measurements.add("snapshot_build_crc_only", elapsed)
            if engine.phase == "FAULT" and fault is None:
                fault = dict(
                    after_seconds=time.monotonic() - start,
                    reason=engine.reason,
                    sent=robot.total_sent,
                    history_commits=engine.history_commits,
                )
            if fault is not None and (
                robot.total_sent != fault["sent"]
                or engine.history_commits != fault["history_commits"]
            ):
                raise RuntimeError("send/history advanced after latched FAULT")
            rows.append(
                dict(
                    after_seconds=now - start,
                    schedule_lateness_s=max(0.0, now - deadline),
                    phase_before=phase_before,
                    phase_after=engine.phase,
                    reason=engine.reason,
                    complete_cycle_s=elapsed
                    if phase_before not in ("FAULT", "SHUTDOWN")
                    else None,
                    readonly_s=elapsed
                    if phase_before in ("FAULT", "SHUTDOWN")
                    else None,
                    accepted_this_cycle=robot.total_sent - sent_before,
                    committed_this_cycle=engine.history_commits - commits_before,
                    sent=robot.total_sent,
                    history_commits=engine.history_commits,
                    timing=dict(engine.last_timing)
                    if phase_before != "FAULT"
                    else None,
                )
            )
            deadline += PERIOD
            now = time.monotonic()
            if now > deadline:
                skipped = math.floor((now - deadline) / PERIOD) + 1
                skipped_slots += skipped
                deadline += skipped * PERIOD  # no catch-up burst, no packet replay
        measured_seconds = time.monotonic() - start
        measurements.local.scope = "after-window"
        report.update(
            collection_complete=measured_seconds >= args.seconds,
            actual_window_seconds=measured_seconds,
            requested_window_seconds=args.seconds,
            engine_phase_final=engine.phase,
            engine_reason_final=engine.reason,
            first_fault=fault,
            cycle_rows=rows,
            schedule_skipped_slots=skipped_slots,
            successful_hold_cycles=sum(
                row["phase_after"] == "HOLD" and row["committed_this_cycle"] == 1
                for row in rows
            ),
            faulting_cycles=sum(
                row["phase_before"] != "FAULT" and row["phase_after"] == "FAULT"
                for row in rows
            ),
            post_fault_readonly_cycles=sum(
                row["phase_before"] == "FAULT" for row in rows
            ),
            accepted_packets=robot.total_sent,
            history_commits=engine.history_commits,
            no_send_after_fault=True,
            feedback_published_total=feedback.sent,
            feedback_skipped_slots=feedback.skipped_slots,
            feedback_errors=list(feedback.errors),
            callback_errors=list(measurements.errors),
            observation_history_shape=list(engine.core.obs_buf_dict["actor_obs"].shape),
            last_onnx_input_shape=None
            if engine.core.last_input is None
            else list(engine.core.last_input.shape),
            last_onnx_raw_shape=None
            if engine.core.last_raw is None
            else list(engine.core.last_raw.shape),
            measurements=measurements.report(),
        )
        report["status"] = (
            "COMPLETE_HOLD_WINDOW" if fault is None else "COMPLETE_WITH_ENGINE_FAULT"
        )
        report["engine_full_window_pass"] = bool(
            fault is None
            and engine.phase == "HOLD"
            and not feedback.errors
            and not measurements.errors
            and measured_seconds >= args.seconds
        )
    finally:
        errors = []
        for resource in reversed(resources):
            try:
                close = getattr(resource, "close", None) or resource.Close
                close()
            except Exception as exc:
                errors.append(type(exc).__name__ + ": " + str(exc))
        if restore is not None:
            restore()
        report["cleanup_errors"] = errors
        if errors:
            report["engine_full_window_pass"] = False


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source-root", type=Path, default=ROOT)
    parser.add_argument("--backend", choices=("before", "after"), required=True)
    parser.add_argument("--seconds", type=float, default=30.0)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    args.source_root = args.source_root.expanduser().resolve()
    args.output = args.output.expanduser().resolve()
    if not math.isfinite(args.seconds) or args.seconds < 30:
        parser.error("both sides require a complete >=30s collection window")
    if not args.output.is_relative_to(ROOT / "evidence"):
        parser.error("write only this project evidence directory")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    report = dict(
        status="SETUP_OR_CAPTURE_ERROR",
        source_root=str(args.source_root),
        backend=args.backend,
        scope="serial actual native SDK loopback diagnostic, not robot/physics/real-time qualification",
        domain=177,
        state_topic=STATE_TOPIC,
        command_topic=COMMAND_TOPIC,
        requested_window_seconds=args.seconds,
        collection_complete=False,
        engine_full_window_pass=False,
        fixed_feedback="HG default q, zero dq/tau/gyro/accel, unit wxyz quaternion, mode_machine5, progressing20ms tick; never follows commands",
        fixed_input="neutral Input.remote once per attempted complete Engine cycle; no lifecycle start/init request",
        timing_definition="All values measured in one process; construction_without_crc = original build_hg duration minus nested original CRC.Crc duration. Both sides delegate unmodified build_hg/CRC exactly once. Complete cycle starts before neutral input and ends after Engine.cycle returns, including wrappers/observer overhead. HOLD still computes original IK+ONNX575->29 before overriding sent target with hold q. Fault-return/read-only rows never count as healthy complete cycles.",
        logger_profile="Engine logger=None on both sides; no disk RuntimeLogger or asynchronous log writer. This is an SDK component profile, not full logging-path qualification.",
        sdk_write_definition="before: full public SDK Write(msg,.01), including SDK match sleep if any; after: full bounded write entry including status/deadline gates and one raw native call. Neither means delivery/actuation; no retry, application command queue or automatic recovery.",
        optional_unmatched_probe="Not run here; independent native unmatched cases are separate evidence, outside this common30s window.",
        script_sha256=sha(__file__),
    )
    # Reserve exclusively before any native initialization. Never overwrite evidence.
    with args.output.open("x") as output:
        try:
            run(args, report)
        except Exception as exc:
            report["exception"] = type(exc).__name__ + ": " + str(exc)
            report["traceback"] = traceback.format_exc()
        json.dump(report, output, ensure_ascii=False, indent=2, allow_nan=False)
        output.write("\n")
    print(
        json.dumps(
            {
                key: report.get(key)
                for key in (
                    "status",
                    "backend",
                    "actual_window_seconds",
                    "engine_full_window_pass",
                    "successful_hold_cycles",
                    "first_fault",
                    "exception",
                )
            },
            ensure_ascii=False,
        )
    )
    return 0 if report.get("engine_full_window_pass") else 1


if __name__ == "__main__":
    raise SystemExit(main())
