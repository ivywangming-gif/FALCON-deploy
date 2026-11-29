"""Whole-loop process liveness supervision, separate from the 20ms motion gate.

The child owns the entire control loop. IPC carries no observations or inference
requests: only ready/count markers, an owned process-group identifier and one
bounded final JSON dictionary. A
revoked run is never restarted. Termination cannot recall an SDK write already
in flight and is not a hardware stop guarantee.
"""

from __future__ import annotations

import importlib
import json
import multiprocessing as mp
import os
import queue
import signal
import threading
import time
import traceback


MAX_RESULT_BYTES = 32768


class Progress:
    """Child-only progress marker; call advance once per completed full cycle.

    ready() follows native initialization/warmup, before the first control cycle.
    This marker is a liveness signal. It never grants another 20ms cycle budget.
    The engine must independently enforce its absolute end-to-end deadline.
    """

    def __init__(self, state, stop):
        self._state = state
        self._stop = stop

    @property
    def stop_requested(self):
        return bool(self._stop.value)

    def ready(self):
        if self.stop_requested:
            return False
        with self._state.get_lock():
            if self._state[0] == 2:
                raise RuntimeError("quiescent run cannot resume")
            self._state[0] = 1
        return True

    def advance(self):
        if self.stop_requested:
            return False
        with self._state.get_lock():
            if self._state[0] == 2:
                raise RuntimeError("quiescent run cannot resume")
            self._state[0] = 1
            self._state[1] += 1
        return True

    def quiescent(self):
        """After motion authority is shut down, enter bounded non-control cleanup."""
        with self._state.get_lock():
            self._state[0] = 2


def _child(module, function, args, kwargs, state, stop, connection):
    # A new POSIX session contains this run's stress descendants too. Killing
    # only the loop worker after a native hang would leave those children alive.
    if os.name == "posix":
        os.setsid()
        with state.get_lock():
            state[2] = os.getpgrp()
    progress = Progress(state, stop)

    def requested_shutdown(_signum, _frame):
        stop.value = 1

    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, requested_shutdown)
    try:
        callable_ = getattr(importlib.import_module(module), function)
        result = callable_(*args, progress=progress, **kwargs)
        if not isinstance(result, dict):
            raise TypeError("supervised function must return a dictionary")
        payload = json.dumps(
            {"kind": "result", "result": result}, allow_nan=False, separators=(",", ":")
        ).encode()
        if len(payload) > MAX_RESULT_BYTES:
            raise ValueError("final result exceeds supervisor bound")
    except BaseException as exc:
        payload = json.dumps(
            {
                "kind": "error",
                "error": f"{type(exc).__name__}: {exc}"[:4096],
                "traceback": traceback.format_exc()[-8192:],
            },
            separators=(",", ":"),
        ).encode()
    try:
        connection.send_bytes(
            payload
        )  # exactly one final result; no periodic pipe traffic
    finally:
        connection.close()


def _read_once(connection, output):
    # A partial/broken pipe frame cannot block the supervising thread. This
    # helper has no control-loop responsibilities and is released by child death.
    try:
        value = connection.recv_bytes(MAX_RESULT_BYTES)
        output.put_nowait(("message", json.loads(value.decode())))
    except BaseException as exc:
        output.put_nowait(("pipe_error", f"{type(exc).__name__}: {exc}"[:4096]))


def _snapshot(state):
    lock = state.get_lock()
    if not lock.acquire(False):
        return None  # never wait for a child that died while holding this lock
    try:
        return int(state[0]), int(state[1]), int(state[2])
    finally:
        lock.release()


def _owned_group_members(group):
    import psutil

    members = []
    for candidate in psutil.process_iter(["pid", "uids", "status"]):
        try:
            if (
                candidate.info["uids"].real == os.getuid()
                and candidate.info["status"] != psutil.STATUS_ZOMBIE
                and os.getpgid(candidate.pid) == group
            ):
                members.append(candidate.pid)
        except (ProcessLookupError, psutil.NoSuchProcess, PermissionError):
            continue
    return members


def _reap(process, grace, graceful=False, process_group=0, report=None):
    started = time.monotonic()
    report = {} if report is None else report
    report["signal_errors"] = []

    def signal_group(signum):
        try:
            os.killpg(process_group, signum)
        except ProcessLookupError:
            pass
        except PermissionError as exc:
            # macOS can return EPERM for an already-empty process group.
            # Do not suppress a denial if any owned group member remains.
            if _owned_group_members(process_group):
                report["signal_errors"].append(str(exc))

    if process.pid is not None:
        if graceful:
            process.join(timeout=grace)
        if process_group == process.pid and os.name == "posix":
            signal_group(signal.SIGTERM)
        if process.is_alive():
            process.terminate()
        process.join(timeout=grace)
        if process.is_alive():
            process.kill()
            process.join(timeout=grace)
        if process_group == process.pid and os.name == "posix":
            signal_group(signal.SIGKILL)
            report["owned_group_remaining"] = _owned_group_members(process_group)
    return time.monotonic() - started


def run_supervised(
    module,
    function,
    args=(),
    *,
    kwargs=None,
    startup_timeout=30.0,
    stall_timeout=0.1,
    shutdown_grace=0.1,
    cleanup_timeout=3.0,
):
    """Run one complete offline loop in a fresh spawn process and return evidence.

    The target signature accepts ``progress=Progress``. It initializes native
    libraries, calls progress.ready(), then calls progress.advance() only after
    full cycles and checks stop_requested. startup_timeout and stall_timeout are
    TEST ONLY liveness bounds, not motion deadlines. Parent SIGINT/SIGTERM is
    forwarded to the child, permanently revokes this run and triggers cleanup.
    """
    import math

    for name, value in (
        ("startup_timeout", startup_timeout),
        ("stall_timeout", stall_timeout),
        ("shutdown_grace", shutdown_grace),
        ("cleanup_timeout", cleanup_timeout),
    ):
        if (
            not isinstance(value, (int, float))
            or not math.isfinite(value)
            or value <= 0
        ):
            raise ValueError(f"invalid {name}")
    if not isinstance(module, str) or not isinstance(function, str):
        raise TypeError("module/function must be importable names")
    if kwargs is not None and "progress" in kwargs:
        raise ValueError("progress is reserved by supervisor")
    context = mp.get_context("spawn")
    state = context.Array("q", [0, 0, 0])
    stop = context.Value("b", 0, lock=False)
    receiver, sender = context.Pipe(duplex=False)
    process = context.Process(
        target=_child,
        args=(module, function, tuple(args), kwargs or {}, state, stop, sender),
    )
    results = queue.Queue(maxsize=1)
    received_signals = []
    previous = {}

    def parent_signal(signum, _frame):
        received_signals.append(signum)
        stop.value = 1
        # Forward promptly; no join, native cleanup or control work in handler.
        if process.pid is not None:
            try:
                import os

                os.kill(process.pid, signum)
            except ProcessLookupError:
                pass

    if threading.current_thread() is threading.main_thread():
        for sig in (signal.SIGINT, signal.SIGTERM):
            previous[sig] = signal.getsignal(sig)
            signal.signal(sig, parent_signal)
    started = time.monotonic()
    ready_at = None
    last_progress_at = None
    quiescent_at = None
    quiescent_count = None
    count = 0
    message = None
    reader = None
    status = "ERROR"
    reason = "supervisor did not start"
    cleanup_s = 0.0
    process_group = 0
    cleanup_report = {}
    try:
        process.start()
        sender.close()
        reader = threading.Thread(
            target=_read_once,
            args=(receiver, results),
            name="falcon-final-result",
            daemon=True,
        )
        reader.start()
        clean_exit_at = None
        while True:
            now = time.monotonic()
            current = _snapshot(state)
            if current is not None:
                ready, current_count, group = current
                if group == process.pid:
                    process_group = group
                if ready and ready_at is None:
                    ready_at = now
                    last_progress_at = now
                if current_count < count:
                    status, reason = "FAULT", "progress counter regressed"
                    break
                if current_count > count:
                    if quiescent_count is not None:
                        status, reason = "FAULT", "control progress after quiescence"
                        break
                    count = current_count
                    last_progress_at = now
                if ready == 2 and quiescent_at is None:
                    quiescent_at, quiescent_count = now, current_count
            if received_signals:
                status, reason = "SHUTDOWN", "parent signal forwarded; run revoked"
                break
            if ready_at is None and now - started >= startup_timeout:
                status, reason = "STARTUP_TIMEOUT", "native startup did not complete"
                break
            if quiescent_at is not None and now - quiescent_at >= cleanup_timeout:
                status, reason = (
                    "CLEANUP_TIMEOUT",
                    "quiescent cleanup exceeded separate bound",
                )
                break
            if (
                quiescent_at is None
                and ready_at is not None
                and now - last_progress_at >= stall_timeout
            ):
                status, reason = "STALL_TIMEOUT", "no completed whole-loop progress"
                break
            try:
                kind, value = results.get_nowait()
            except queue.Empty:
                kind = value = None
            if kind == "message":
                message = value
                if value.get("kind") == "result" and isinstance(
                    value.get("result"), dict
                ):
                    status, reason = "COMPLETED", "bounded final result received"
                else:
                    status, reason = (
                        "ERROR",
                        str(value.get("error", "invalid final result")),
                    )
                break
            if kind == "pipe_error":
                status, reason = "CRASH", value
                break
            if not process.is_alive():
                if process.exitcode != 0:
                    status, reason = (
                        "CRASH",
                        f"child exited with code {process.exitcode}",
                    )
                    break
                if clean_exit_at is None:
                    clean_exit_at = now
                elif now - clean_exit_at >= 0.05:
                    status, reason = "CRASH", "child exited without final result"
                    break
            # All waits/reaping are parent-side, outside the 50Hz child stack.
            time.sleep(min(0.005, stall_timeout / 10.0))
    except BaseException as exc:
        status, reason = "ERROR", f"{type(exc).__name__}: {exc}"
    finally:
        stop.value = 1  # permanent run revocation before any termination/reaping
        cleanup_s = _reap(
            process,
            shutdown_grace,
            graceful=message is not None,
            process_group=process_group,
            report=cleanup_report,
        )
        sender.close()
        receiver.close()
        if reader is not None:
            reader.join(timeout=shutdown_grace)
        for sig, handler in previous.items():
            signal.signal(sig, handler)
    if received_signals:
        status, reason = "SHUTDOWN", "parent signal forwarded; run revoked"
    elif status == "COMPLETED" and process.exitcode != 0:
        status, reason = (
            "ERROR",
            "final result received but child did not exit normally",
        )
    elif status == "COMPLETED" and (
        cleanup_report.get("owned_group_remaining")
        or cleanup_report.get("signal_errors")
    ):
        status, reason = "ERROR", "owned subprocess cleanup not verified"
    return dict(
        status=status,
        reason=reason,
        result=None if message is None or status != "COMPLETED" else message["result"],
        progress_cycles=count,
        startup_s=None if ready_at is None else ready_at - started,
        elapsed_s=time.monotonic() - started,
        cleanup_s=cleanup_s,
        child_exitcode=process.exitcode,
        child_alive=process.is_alive(),
        isolated_process_group=process_group,
        subprocess_cleanup=cleanup_report,
        forwarded_signals=received_signals,
        startup_timeout_s=startup_timeout,
        stall_timeout_s=stall_timeout,
        cleanup_timeout_s=cleanup_timeout,
        quiescent_seen=quiescent_at is not None,
        threshold_review="TEST ONLY liveness bounds",
        scope="Whole-loop liveness only; child must enforce its own 20ms complete cycle gate. In-flight SDK writes cannot be recalled; no hardware stop guarantee.",
    )
