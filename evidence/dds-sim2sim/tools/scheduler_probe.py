#!/usr/bin/env python3
"""Read-only SCHED_OTHER timer probe; no DDS, policy, physics or stress workers.

Example (run ONLY when the experiment scheduler explicitly starts this probe):
  python3 /tmp/falcon-round3-scheduler-probe.py --count 1000 --output probe.json

Defaults: original Linux Pacer algorithm then CLOCK_MONOTONIC/TIMER_ABSTIME,
1000 waits of 20 ms each. All samples stay in memory; JSON is written after the
measurements. Nothing changes scheduler, affinity, nice, timer slack or kernel.
This Python userspace probe is NOT a cyclictest-equivalent calibration.
"""
from __future__ import annotations

import argparse
import ctypes
import errno
import hashlib
import json
import math
import os
from pathlib import Path
import platform
import sys
import time
from typing import Any

TIMER_ABSTIME = 1  # Linux/POSIX value, passed only to clock_nanosleep.


class Timespec(ctypes.Structure):
    _fields_ = [("tv_sec", ctypes.c_long), ("tv_nsec", ctypes.c_long)]


def load_clock_api() -> tuple[Any, int]:
    """Require the native API; no fallback if unavailable."""
    libc = ctypes.CDLL(None, use_errno=True)
    libc.clock_nanosleep.argtypes = (
        ctypes.c_int, ctypes.c_int, ctypes.POINTER(Timespec),
        ctypes.POINTER(Timespec),
    )
    libc.clock_nanosleep.restype = ctypes.c_int
    libc.clock_getres.argtypes = (ctypes.c_int, ctypes.POINTER(Timespec))
    libc.clock_getres.restype = ctypes.c_int
    resolution = Timespec()
    if libc.clock_getres(time.CLOCK_MONOTONIC, ctypes.byref(resolution)) != 0:
        code = ctypes.get_errno()
        raise OSError(code, os.strerror(code), "clock_getres")
    return libc, resolution.tv_sec * 1_000_000_000 + resolution.tv_nsec


def quantile(values: list[int], probability: float) -> float | None:
    if not values:
        return None
    ordered = sorted(values)
    offset = (len(ordered) - 1) * probability
    lo = math.floor(offset)
    hi = math.ceil(offset)
    return ordered[lo] + (ordered[hi] - ordered[lo]) * (offset - lo)


def statistics_ns(values: list[int]) -> dict[str, Any]:
    if not values:
        return {"count": 0}
    # Original integers are kept in raw rows. Summary float conversion only
    # affects aggregate presentation, never the strict > threshold comparison.
    return {
        "count": len(values),
        "min_ns": min(values),
        "mean_ns": sum(values) / len(values),
        "p50_ns": quantile(values, .5),
        "p95_ns": quantile(values, .95),
        "p99_ns": quantile(values, .99),
        "p99_9_ns": quantile(values, .999),
        "max_ns": max(values),
    }


def readonly_environment(native_resolution_ns: int) -> dict[str, Any]:
    clocks = {}
    for name in ("monotonic", "perf_counter", "process_time", "thread_time"):
        info = time.get_clock_info(name)
        clocks[name] = {
            "implementation": info.implementation,
            "resolution_s": info.resolution,
            "monotonic": info.monotonic,
            "adjustable": info.adjustable,
        }
    try:
        timer_slack = Path("/proc/self/timerslack_ns").read_text().strip()
    except OSError as exc:
        timer_slack = {"unavailable": str(exc)}
    return {
        "pid": os.getpid(),
        "uid": os.getuid(),
        "euid": os.geteuid(),
        "kernel": platform.uname()._asdict(),
        "python": sys.version,
        "scheduler_policy": os.sched_getscheduler(0),
        "scheduler_policy_name": "SCHED_OTHER",
        "scheduler_priority": os.sched_getparam(0).sched_priority,
        "cpu_affinity_readonly": sorted(os.sched_getaffinity(0)),
        "nice_readonly": os.getpriority(os.PRIO_PROCESS, 0),
        "timer_slack_ns_readonly": timer_slack,
        "clock_monotonic_id": time.CLOCK_MONOTONIC,
        "clock_monotonic_native_resolution_ns": native_resolution_ns,
        "python_clock_info": clocks,
    }


def summary(samples: list[dict[str, Any]], period_ns: int) -> dict[str, Any]:
    intervals = [r["actual_wake_interval_ns"] for r in samples
                 if r["actual_wake_interval_ns"] is not None]
    lateness = [r["wake_minus_planned_release_ns"] for r in samples]
    return {
        "samples": len(samples),
        "actual_wake_interval": statistics_ns(intervals),
        "wake_minus_planned_release": statistics_ns(lateness),
        "wait_boundary_wall": statistics_ns([r["wait_boundary_wall_ns"] for r in samples]),
        "process_cpu_during_wait_boundaries": statistics_ns(
            [r["process_cpu_wait_ns"] for r in samples]),
        "actual_interval_gt_period_count": sum(v > period_ns for v in intervals),
        "actual_interval_gt_20ms_count": sum(v > 20_000_000 for v in intervals),
        "actual_interval_gt_25ms_count": sum(v > 25_000_000 for v in intervals),
        "actual_interval_gt_40ms_count": sum(v > 40_000_000 for v in intervals),
        "wake_lateness_gt_50us_count": sum(v > 50_000 for v in lateness),
        "wake_lateness_gt_100us_count": sum(v > 100_000 for v in lateness),
        "wake_lateness_gt_1ms_count": sum(v > 1_000_000 for v in lateness),
        "wake_lateness_gt_2ms_count": sum(v > 2_000_000 for v in lateness),
        "wake_lateness_gt_5ms_count": sum(v > 5_000_000 for v in lateness),
        "skipped_release_count": sum(r["skipped_releases"] for r in samples),
        "clock_nanosleep_eintr_count": sum(r["eintr_retries"] for r in samples),
        "first_to_last_wake_elapsed_ns": (
            samples[-1]["wake_ns"] - samples[0]["wake_ns"] if samples else None),
        "first_to_last_selected_release_elapsed_ns": (
            samples[-1]["planned_release_ns"] - samples[0]["planned_release_ns"]
            if samples else None),
    }


def run_mode(mode: str, count: int, period_ns: int, libc: Any) -> dict[str, Any]:
    samples: list[dict[str, Any]] = []
    period_s = period_ns / 1_000_000_000
    before_policy = os.sched_getscheduler(0)
    cpu_begin = time.process_time_ns()
    wall_begin = time.monotonic_ns()
    # Preserve the production Pacer's float monotonic deadline/period arithmetic.
    # Its epoch/plan nanoseconds below are rounded representations of that float.
    deadline_s = time.monotonic() if mode == "pacer" else None
    deadline_ns = time.monotonic_ns() if mode == "abstime" else round(deadline_s * 1e9)
    epoch_ns = deadline_ns
    previous_wake = None
    periods_advanced = 0
    failure = None
    exit_code = 0
    for index in range(1, count + 1):
        try:
            skipped = 0
            requested_sleep_s = None
            if mode == "pacer":
                # Exact Linux algorithm from sim2real/minimal/pacing.py:24-32.
                # Instrumentation surrounds the sleep and does not change the
                # next deadline rule or the original final remaining-time read.
                deadline_s += period_s
                original_release_ns = round(deadline_s * 1e9)
                now_s = time.monotonic()
                if deadline_s <= now_s:
                    skipped = int((now_s - deadline_s) / period_s) + 1
                    deadline_s += skipped * period_s
                planned_release_ns = round(deadline_s * 1e9)
            else:
                # Same skip/no-catch-up rule, integer deadline for native API.
                deadline_ns += period_ns
                original_release_ns = deadline_ns
                now_ns = time.monotonic_ns()
                if deadline_ns <= now_ns:
                    skipped = (now_ns - deadline_ns) // period_ns + 1
                    deadline_ns += skipped * period_ns
                planned_release_ns = deadline_ns
            periods_advanced += 1 + skipped
            request = (Timespec(planned_release_ns // 1_000_000_000,
                                planned_release_ns % 1_000_000_000)
                       if mode == "abstime" else None)
            cpu_enter = time.process_time_ns()
            enter_ns = time.monotonic_ns()
            retries = 0
            if mode == "pacer":
                requested_sleep_s = max(0, deadline_s - time.monotonic())
                time.sleep(requested_sleep_s)
            else:
                # POSIX returns an errno value directly. EINTR retries preserve
                # the exact same absolute deadline; no relative restart drift.
                while True:
                    code = libc.clock_nanosleep(time.CLOCK_MONOTONIC,
                                                TIMER_ABSTIME,
                                                ctypes.byref(request), None)
                    if code == 0:
                        break
                    if code == errno.EINTR:
                        retries += 1
                        continue
                    raise OSError(code, os.strerror(code), "clock_nanosleep")
            wake_ns = time.monotonic_ns()
            cpu_exit = time.process_time_ns()
            samples.append({
                "index_1based": index,
                "nominal_release_number_including_skips": periods_advanced,
                "original_next_release_before_skip_ns": original_release_ns,
                "planned_release_ns": planned_release_ns,
                "sleep_enter_boundary_ns": enter_ns,
                "wake_ns": wake_ns,
                "actual_wake_interval_ns": (
                    None if previous_wake is None else wake_ns - previous_wake),
                "wake_minus_planned_release_ns": wake_ns - planned_release_ns,
                "wait_boundary_wall_ns": wake_ns - enter_ns,
                "requested_relative_sleep_s": requested_sleep_s,
                "skipped_releases": skipped,
                "eintr_retries": retries,
                "process_cpu_enter_ns": cpu_enter,
                "process_cpu_exit_ns": cpu_exit,
                "process_cpu_wait_ns": cpu_exit - cpu_enter,
            })
            previous_wake = wake_ns
        except BaseException as exc:
            # Retain completed raw rows if an operator interrupts a bounded run.
            failure = {"type": type(exc).__name__, "message": str(exc),
                       "incomplete_iteration_1based": index}
            exit_code = 130 if isinstance(exc, KeyboardInterrupt) else 1
            break
    wall_end = time.monotonic_ns()
    cpu_end = time.process_time_ns()
    return {
        "mode": mode,
        "status": "COMPLETED" if failure is None else "INCOMPLETE",
        "failure": failure,
        "exit_code": exit_code,
        "period_ns": period_ns,
        "requested_count": count,
        "pacing_epoch_ns": epoch_ns,
        "pacing_epoch_scope": (
            "Rounded representation of original Pacer float monotonic epoch"
            if mode == "pacer" else "Integer CLOCK_MONOTONIC epoch"),
        "scheduler_policy_before": before_policy,
        "scheduler_policy_after": os.sched_getscheduler(0),
        "mode_start_ns": wall_begin,
        "mode_end_ns": wall_end,
        "mode_wall_ns": wall_end - wall_begin,
        "mode_process_cpu_start_ns": cpu_begin,
        "mode_process_cpu_end_ns": cpu_end,
        "mode_process_cpu_ns": cpu_end - cpu_begin,
        "summary": summary(samples, period_ns),
        "samples": samples,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--count", "--iterations", dest="count", type=int, default=1000,
                        help="Waits per selected mode (default: 1000)")
    parser.add_argument("--period-ms", type=float, default=20.0)
    parser.add_argument("--modes", nargs="+", choices=("pacer", "abstime"),
                        default=["pacer", "abstime"],
                        help="Execution order; default: pacer abstime")
    parser.add_argument("--output", type=Path, required=True,
                        help="New JSON file for raw rows and summaries; never overwritten")
    args = parser.parse_args()
    if args.count < 1:
        parser.error("--count must be at least 1")
    if not math.isfinite(args.period_ms) or args.period_ms <= 0:
        parser.error("--period-ms must be positive and finite")
    period_ns = round(args.period_ms * 1_000_000)
    if period_ns < 1:
        parser.error("--period-ms must round to at least 1 nanosecond")
    if len(set(args.modes)) != len(args.modes):
        parser.error("Each mode may be selected only once")
    if sys.platform != "linux" or not hasattr(os, "sched_getscheduler"):
        parser.error("This diagnostic requires native Linux scheduler/clock APIs")
    if os.geteuid() == 0:
        parser.error("Run as the ordinary unprivileged user, without sudo")
    if os.sched_getscheduler(0) != os.SCHED_OTHER:
        parser.error("Requires inherited SCHED_OTHER; this tool will not change policy")
    if args.output.exists():
        parser.error(f"Output already exists: {args.output}")
    libc, resolution_ns = load_clock_api()
    document: dict[str, Any] = {
        "schema_version": 1,
        "probe_source_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        "purpose": "Independent SCHED_OTHER userspace release-timer diagnostic",
        "created_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "configuration": {"count_per_mode": args.count, "period_ns": period_ns,
                          "mode_order": args.modes},
        "environment": readonly_environment(resolution_ns),
        "constraints": {
            "scheduler_changed": False,
            "affinity_changed": False,
            "nice_changed": False,
            "timer_slack_changed": False,
            "kernel_changed": False,
            "robot_or_dds_initialized": False,
            "stress_workers_started": False,
            "disk_io_during_timed_modes": False,
        },
        "measurement_scope": {
            "timestamps": "CLOCK_MONOTONIC nanoseconds; Pacer float plans are rounded for JSON",
            "enter": "Python boundary before remaining-time calculation / ctypes call, not kernel syscall entry",
            "wake": "First Python monotonic_ns read after sleep returns; includes Python/ctypes return overhead",
            "process_cpu": "process_time_ns; per-wait boundaries and whole mode (including row recording) separately",
            "workload": "Timer waits and measurement only; no control computation or deliberate stress",
            "file_io": "All raw rows kept in memory and serialized only after selected modes end",
            "interpretation": "Not cyclictest-equivalent calibration; not a real-time certification or deployment acceptance test",
            "strict_20ms": "Raw >20ms interval counts remain literal; a different metric does not turn prior strict failures into passes",
            "skip_rule": "Both modes skip missed planned releases; no catch-up bursts",
        },
        "runs": [],
    }
    result_code = 0
    for mode in args.modes:
        run = run_mode(mode, args.count, period_ns, libc)
        document["runs"].append(run)
        if run["exit_code"]:
            result_code = run["exit_code"]
            break
    document["status"] = "COMPLETED" if result_code == 0 else "INCOMPLETE"
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("x") as handle:
        json.dump(document, handle, indent=2, allow_nan=False)
        handle.write("\n")
    # Presentation is outside every measured mode.
    print(json.dumps({"output": str(args.output.resolve()), "status": document["status"],
                      "runs": [{"mode": r["mode"], "summary": r["summary"]}
                               for r in document["runs"]]}, allow_nan=False))
    return result_code


if __name__ == "__main__":
    raise SystemExit(main())
