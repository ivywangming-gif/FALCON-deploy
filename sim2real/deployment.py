"""Formal FALCON SDK deployment lifecycle, shared by isolated and reviewed modes.

The public CLI uses this worker through whole-loop supervision. Tests may inject a
transport factory at the Python API boundary; no CLI flag replaces admission.
"""

from __future__ import annotations

import json
import math
import queue
import re
import time
from collections import Counter, defaultdict
from pathlib import Path

from sim2real.admission import TRUSTED_KEYS, protected_files, verify_review
from sim2real.commands import Command, apply_command
from sim2real.minimal.config import load_config, provenance
from sim2real.minimal.engine import Engine
from sim2real.minimal.integrity import IntegrityMonitor, runtime_paths
from sim2real.minimal.pacing import Pacer
from sim2real.minimal.protocol import SingleInstance
from sim2real.minimal.runner import statistics
from sim2real.minimal.runtime_log import RuntimeLogger, environment_metadata
from sim2real.minimal.state import Watchdog


def _script(path):
    if path is None:
        return []
    entries = json.loads(Path(path).read_text())
    if not isinstance(entries, list) or len(entries) > 100000:
        raise ValueError("input script must be a bounded list")
    previous = -1.0
    for item in entries:
        if not isinstance(item, dict) or set(item) - {"at", "kind", "value", "key"}:
            raise ValueError("invalid input script entry")
        at = item.get("at")
        if (
            type(at) not in (int, float)
            or not math.isfinite(at)
            or at < 0
            or at < previous
        ):
            raise ValueError("input script time must be nonnegative and ordered")
        previous = at
        if item.get("kind") == "keyboard":
            if not isinstance(item.get("key"), str) or not 1 <= len(item["key"]) <= 16:
                raise ValueError("invalid keyboard key")
        else:
            Command.create(item.get("kind"), item.get("value"))
    return entries


def _progress(progress, name, *args):
    if progress is not None:
        getattr(progress, name)(*args)


def run_session(
    options,
    *,
    transport_factory=None,
    progress=None,
    input_relay=None,
    command_source=None,
):
    """Run the production chain; no auto policy takeover or auto control release.

    sdk-test uses domain 177, loopback and fixed test topics via the same adapter,
    StateReceiver, Engine and final gate as real. The external isolated peer is
    deliberately not embedded into the production worker.
    """
    config = load_config(options.get("config"))
    mode = options.get("mode", "sdk-test")
    if mode not in ("sdk-test", "real", "real-readonly"):
        raise ValueError("unsupported SDK deployment mode")
    seconds = options.get("seconds", 24.0)
    if type(seconds) not in (int, float) or not math.isfinite(seconds) or seconds <= 0:
        raise ValueError("seconds must be finite and positive")
    backend = options.get("backend", "cpp_sdk")
    if backend not in ("cpp_sdk", "python_sdk"):
        raise ValueError("unknown SDK backend; fallback is forbidden")
    inputs = _script(options.get("input_script"))
    if mode == "real-readonly" and (
        inputs
        or options.get("keyboard")
        or options.get("release_control")
        or command_source is not None
    ):
        raise PermissionError(
            "readonly mode cannot issue control commands or release ownership"
        )
    # Crucially, signed admission precedes even importing the SDK adapter or calling
    # a factory. Config/model integrity and script syntax also precede connection.
    permit = None
    if mode in ("real", "real-readonly"):
        permit = verify_review(
            options.get("review_file"),
            config,
            scope="motion" if mode == "real" else "readonly",
        )
        permit.check(scope="connect")
    elif options.get("release_control"):
        raise PermissionError("isolated tests never call real control release")
    if transport_factory is None:
        from sim2real.minimal.sdk_backend import create_transport

        transport_factory = create_transport
    output = Path(
        options.get("output_dir", Path(__file__).resolve().parents[1] / "evidence")
    )
    output.mkdir(parents=True, exist_ok=True)
    label = options.get("label", "deployment")
    if (
        not isinstance(label, str)
        or not label.replace("-", "").replace("_", "").isalnum()
    ):
        raise ValueError("invalid evidence label")
    trace_path = output / (label + ".jsonl")
    if trace_path.exists() or trace_path.with_suffix(".jsonl.gz").exists():
        raise FileExistsError("evidence label already exists")
    transport = engine = monitor = logger = instance = None
    samples = defaultdict(list)
    phases = Counter()
    skipped = cycles = inputs_applied = 0
    network_initialized = False
    result = None
    reason = ""
    status = "FAIL"
    source = provenance(config)
    try:
        # Same-project exclusion, acquired only after signed admission and before
        # any SDK factory. This cannot detect independent third-party controllers.
        if permit is None:
            instance_name = "falcon-round2-engine-dds-177"
        else:
            interface = permit.communication["interface"]
            if re.fullmatch(r"[A-Za-z0-9_.:-]{1,64}", interface) is None:
                raise ValueError("reviewed network interface has invalid characters")
            instance_name = "falcon-g1-real-domain0-" + interface
        instance = SingleInstance(instance_name)
        logger = RuntimeLogger(trace_path, max_bytes=1024**3)
        watched = runtime_paths(config) + protected_files()
        if permit is not None:
            watched += [permit.review_file, TRUSTED_KEYS]
        # Establish monitoring before a real DDS factory can run. The monitor is
        # replaced with the Engine's detached configs before enabling any send.
        monitor = IntegrityMonitor([config], watched, output_dir=output)
        if permit is not None:
            permit.attach_monitor(monitor)
            permit.check(scope="motion" if mode == "real" else "readonly")
            if options.get("release_control"):
                permit.check(scope="release")
        transport = transport_factory(
            config,
            backend,
            mode="loopback-dds" if mode == "sdk-test" else mode,
            communication=None if permit is None else permit.communication,
            permit=permit,
        )
        network_initialized = True
        if mode != "real-readonly":
            engine = Engine(
                config,
                transport,
                original_ik=True,
                logger=logger,
                permit=permit,
                cancelled=(lambda: bool(progress.stop_requested)) if progress else None,
            )
            old_monitor = monitor
            monitor = IntegrityMonitor(
                [engine.config, engine.core.config], watched, output_dir=output
            )
            engine.integrity = monitor
            if permit is not None:
                permit.attach_monitor(monitor)
            old_monitor.close()
        metadata_accepted = logger.record(
            dict(
                kind="metadata",
                trace_schema=3,
                production_entry=True,
                mode=mode,
                backend=backend,
                environment=environment_metadata(),
                **source,
                real_robot_authorized=mode == "real" and permit is not None,
                real_readonly_authorized=mode == "real-readonly" and permit is not None,
                isolated=mode == "sdk-test",
                options=dict(
                    reference="original",
                    init_shape="linear",
                    rate_study=None,
                    diagnostic_untrained=False,
                ),
            )
        )
        if not metadata_accepted:
            raise OSError("deployment metadata logger unavailable")
        if mode != "real-readonly":
            if not transport.wait_ready(timeout=2.0):
                raise TimeoutError("command receiver did not match during startup")
        # Policy construction/warm-up is outside timed operation. First-frame
        # waiting remains bounded; it never treats an old frame as new.
        first_deadline = time.monotonic() + 0.5
        while True:
            transport.poll()
            snap = transport.receiver.snapshot()
            if snap is not None:
                if not snap.valid:
                    raise ValueError("invalid first state: " + snap.reason)
                break
            if time.monotonic() >= first_deadline:
                raise TimeoutError("first state timeout")
            if progress is not None and progress.stop_requested:
                raise PermissionError(
                    "supervisor stop requested during first-frame wait"
                )
            time.sleep(0.002)
        if mode == "real":
            if options.get("release_control"):
                transport.release_control()  # explicit request + independent release scope
            if transport.enable_control() is False:
                raise PermissionError("transport refused reviewed control enable")
            engine.authorize_reviewed()
        elif mode == "sdk-test":
            if transport.enable_control() is False:
                raise PermissionError("transport refused isolated control enable")
            engine.authorize_offline()
        else:
            permit.check(scope="readonly")
            transport.query_control()
        pacer = Pacer()
        started = time.monotonic()
        input_index = 0
        previous_start = None
        _progress(progress, "ready")
        watchdog = Watchdog(
            started_at=started,
            first_timeout=0.5,
            max_age=0.06,
            expected_mode=config["UNITREE_LEGGED_CONST"]["MODE_MACHINE"],
            max_source_gap=0.06,
        )
        while time.monotonic() - started < seconds:
            complete_start = time.perf_counter()
            if previous_start is not None:
                samples["actual_period_s"].append(complete_start - previous_start)
            previous_start = complete_start
            now = time.monotonic()
            transport.poll()
            if progress is not None and progress.stop_requested:
                raise PermissionError("supervisor requested shutdown")
            if mode == "real-readonly":
                permit.check(scope="readonly")
                problem = monitor.check() or watchdog.check(
                    transport.receiver.snapshot(), time.monotonic()
                )
                if problem:
                    raise RuntimeError(problem)
                cycles += 1
            else:
                raw_input = dict(
                    kind="raw_input",
                    time=time.monotonic(),
                    keyboard=[],
                    remote=None,
                    commands=[],
                    control_confirmed=transport.control_confirmed,
                )
                if command_source is not None:
                    for command in command_source.drain():
                        apply_command(engine, command)
                        raw_input["commands"].append(
                            dict(
                                kind=command.kind,
                                value=command.value,
                                received_at=command.received_at,
                                valid_until=command.valid_until,
                            )
                        )
                remote = transport.remote
                if remote is not None:
                    keys, axes, received_at = remote
                    engine.input.remote(keys, axes[:3], received_at)
                    raw_input["remote"] = dict(
                        keys=keys, axes=axes[:3], received_at=received_at
                    )
                if input_relay is not None:
                    messages, overflow = input_relay
                    if overflow.value:
                        raise RuntimeError("keyboard relay unavailable or overflowed")
                    while True:
                        try:
                            key = messages.get_nowait()
                        except queue.Empty:
                            break
                        engine.input.keyboard(key)
                        raw_input["keyboard"].append(key)
                while (
                    input_index < len(inputs)
                    and now - started >= inputs[input_index]["at"]
                ):
                    item = inputs[input_index]
                    if item["kind"] == "keyboard":
                        engine.input.keyboard(item["key"])
                        raw_input["keyboard"].append(item["key"])
                    else:
                        command = Command.create(item["kind"], item.get("value"))
                        apply_command(engine, command)
                        raw_input["commands"].append(
                            dict(
                                kind=command.kind,
                                value=command.value,
                                received_at=command.received_at,
                                valid_until=command.valid_until,
                            )
                        )
                    input_index += 1
                    inputs_applied += 1
                raw_input["time"] = time.monotonic()
                if not logger.record(raw_input):
                    raise RuntimeError("raw input logger unavailable")
                engine.cycle(started_at=complete_start)
                samples["whole_control_cycle_s"].append(
                    time.perf_counter() - complete_start
                )
                phases[engine.phase] += 1
                cycles += 1
                for key, value in engine.last_timing.items():
                    if isinstance(value, (int, float)):
                        samples[key].append(value)
                if engine.phase in ("FAULT", "SHUTDOWN"):
                    reason = engine.reason
                    status = "PASS" if engine.phase == "SHUTDOWN" else "FAIL"
                    break
            _progress(progress, "advance")
            skipped += pacer.wait()
        else:
            status = "PASS"
        if engine is not None and engine.phase == "FAULT":
            status = "FAIL"
            reason = engine.reason
        footer_accepted = logger.record(
            dict(
                kind="shutdown",
                total_sent=transport.total_sent,
                history_commits=0 if engine is None else engine.history_commits,
                phase=None if engine is None else engine.phase,
                reason=reason,
            )
        )
        if not footer_accepted:
            raise OSError("deployment shutdown logger unavailable")
        _progress(progress, "quiescent")
        result = dict(
            status=status,
            reason=reason,
            production_entry=True,
            mode=mode,
            backend=backend,
            network_initialized=network_initialized,
            isolated=mode == "sdk-test",
            real_robot_authorized=mode == "real" and permit is not None,
            real_readonly_authorized=mode == "real-readonly" and permit is not None,
            qualification_scope="production lifecycle execution; target 600s and physical acceptance require independent laboratory evidence",
            cycles=cycles,
            successful_cycles=0 if engine is None else engine.history_commits,
            failed_cycles=phases["FAULT"],
            skipped_cycles=0
            if engine is None
            else cycles - engine.history_commits - phases["FAULT"] - phases["SHUTDOWN"],
            inputs_applied=inputs_applied,
            skipped_periods=skipped,
            phases=dict(phases),
            sent=transport.total_sent,
            history_commits=0 if engine is None else engine.history_commits,
            timing={key: statistics(value) for key, value in samples.items()},
            trace=str(trace_path),
            **source,
        )
        return result
    except BaseException as exc:
        if engine is not None and engine.phase not in ("FAULT", "SHUTDOWN"):
            engine.fault(f"{type(exc).__name__}: {exc}")
        raise
    finally:
        try:
            # Revocation precedes cleanup. No fallback transport or reconnection exists.
            if permit is not None:
                permit.revoke("session ended")
            if command_source is not None:
                command_source.revoke()
            if engine is not None:
                try:
                    engine.close()
                finally:
                    if monitor is not None:
                        monitor.close()
                    if logger is not None:
                        logger.close()
            else:
                try:
                    if transport is not None:
                        transport.close()
                finally:
                    if monitor is not None:
                        monitor.close()
                    if logger is not None:
                        logger.close()
            if result is not None and logger is not None and logger.error:
                result["status"] = "FAIL"
                result["reason"] = "deployment log failed: " + logger.error
        finally:
            if instance is not None:
                instance.close()


def worker(options, input_relay=None, *, progress):
    return run_session(options, progress=progress, input_relay=input_relay)


def run(options):
    from sim2real.minimal.runner import KeyboardRelay
    from sim2real.minimal.supervisor import run_supervised

    relay = KeyboardRelay() if options.get("keyboard") else None
    try:
        channel = None if relay is None else (relay.queue, relay.overflow)
        return run_supervised(
            __name__,
            "worker",
            args=(options, channel),
            startup_timeout=30,
            stall_timeout=0.1,
        )
    finally:
        if relay is not None:
            relay.close()
