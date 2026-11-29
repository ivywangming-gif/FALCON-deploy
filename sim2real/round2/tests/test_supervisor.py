"""Actual spawn/native blocking coverage; memory/files only, no SDK/network."""
from pathlib import Path
import ctypes
import json
import multiprocessing as mp
import signal
import subprocess
import sys
import time

import pytest

from sim2real.minimal.supervisor import run_supervised


MODULE = "sim2real.round2.tests.test_supervisor"


def completed(*, progress):
    time.sleep(0.03)
    progress.ready()
    for _ in range(5):
        time.sleep(0.005)
        assert progress.advance()
    return {"cycles": 5, "scope": "synthetic whole loop"}


def native_hang(ready_file=None, *, progress):
    progress.ready()
    progress.advance()
    if ready_file:
        Path(ready_file).write_text("ready")
    # C library sleep releases the Python GIL. SIGTERM can interrupt one sleep,
    # but no Python result/pulse follows; a second native sleep ignores shutdown.
    while True:
        ctypes.CDLL(None).sleep(60)


def startup_hang(*, progress):
    while True:
        ctypes.CDLL(None).sleep(60)


def native_exit(*, progress):
    progress.ready()
    ctypes.CDLL(None)._exit(23)


def oversized(*, progress):
    return {"too_large": "x" * 40000}


def bad_result(*, progress):
    return [1, 2, 3]


def raises(*, progress):
    raise RuntimeError("injected child failure")


def slow_cycles(*, progress):
    progress.ready()
    for _ in range(4):
        time.sleep(0.03)
        progress.advance()
    return {"cycles": 4, "enforced_20ms_by_supervisor": False}


def quiescent_cleanup(*, progress):
    progress.ready()
    progress.advance()
    progress.quiescent()
    time.sleep(0.15)
    try:
        progress.advance()
    except RuntimeError:
        return {"resume_blocked": True}
    raise AssertionError("quiescent run resumed")


def quiescent_hang(*, progress):
    progress.ready()
    progress.quiescent()
    while True:
        ctypes.CDLL(None).sleep(60)


def lock_hang(*, progress):
    progress.ready()
    progress.advance()
    time.sleep(0.03)
    progress._state.get_lock().acquire()
    while True:
        ctypes.CDLL(None).sleep(60)


def test_success_uses_whole_loop_progress_and_one_final_result():
    result = run_supervised(MODULE, "completed", stall_timeout=0.2)
    assert result["status"] == "COMPLETED", result
    assert result["result"]["cycles"] == 5
    assert result["progress_cycles"] == 5
    assert not result["child_alive"]


@pytest.mark.parametrize("name,expected", [("native_hang", "STALL_TIMEOUT"), ("startup_hang", "STARTUP_TIMEOUT"), ("lock_hang", "STALL_TIMEOUT")])
def test_actual_native_hang_and_locked_progress_are_bounded(name, expected):
    before = {child.pid for child in mp.active_children()}
    started = time.monotonic()
    result = run_supervised(MODULE, name, startup_timeout=2, stall_timeout=0.1, shutdown_grace=0.05)
    assert result["status"] == expected, result
    assert result["result"] is None
    assert not result["child_alive"]
    assert time.monotonic() - started < 3
    assert {child.pid for child in mp.active_children()} == before


def test_abrupt_native_exit_is_detected():
    result = run_supervised(MODULE, "native_exit", startup_timeout=2, stall_timeout=0.2)
    assert result["status"] == "CRASH", result
    assert result["child_exitcode"] == 23
    assert result["result"] is None and not result["child_alive"]


@pytest.mark.parametrize("name,expected", [("oversized", "exceeds supervisor bound"), ("bad_result", "must return a dictionary"), ("raises", "injected child failure")])
def test_final_result_is_bounded_and_errors_are_explicit(name, expected):
    result = run_supervised(MODULE, name, startup_timeout=2)
    assert result["status"] == "ERROR", result
    assert expected in result["reason"]
    assert result["result"] is None and not result["child_alive"]


def test_liveness_supervision_does_not_claim_to_enforce_20ms():
    result = run_supervised(MODULE, "slow_cycles", startup_timeout=2, stall_timeout=0.1)
    assert result["status"] == "COMPLETED", result
    assert not result["result"]["enforced_20ms_by_supervisor"]
    assert "child must enforce its own 20ms" in result["scope"]


def test_quiescent_cleanup_has_separate_budget_and_cannot_resume():
    result = run_supervised(MODULE, "quiescent_cleanup", stall_timeout=0.05, cleanup_timeout=0.5)
    assert result["status"] == "COMPLETED", result
    assert result["result"]["resume_blocked"] and result["quiescent_seen"]


def test_quiescent_native_cleanup_hang_still_terminates():
    result = run_supervised(MODULE, "quiescent_hang", stall_timeout=0.05, cleanup_timeout=0.1, shutdown_grace=0.05)
    assert result["status"] == "CLEANUP_TIMEOUT", result
    assert result["result"] is None and not result["child_alive"]


@pytest.mark.parametrize("signum", [signal.SIGINT, signal.SIGTERM])
def test_parent_signals_forward_revoke_and_reap(tmp_path, signum):
    ready_file = tmp_path / "ready"
    output_file = tmp_path / "result.json"
    process = subprocess.Popen([sys.executable, "-m", MODULE, "--signal-harness", str(ready_file), str(output_file)], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    try:
        started = time.monotonic()
        while not ready_file.exists() and process.poll() is None and time.monotonic() - started < 4:
            time.sleep(0.01)
        assert ready_file.exists(), process.communicate(timeout=1)
        process.send_signal(signum)
        stdout, stderr = process.communicate(timeout=3)
        assert process.returncode == 0, (stdout, stderr)
        result = json.loads(output_file.read_text())
        assert result["status"] == "SHUTDOWN", result
        assert signum in result["forwarded_signals"]
        assert result["result"] is None and not result["child_alive"]
    finally:
        if process.poll() is None:
            process.kill()
            process.communicate(timeout=2)


@pytest.mark.parametrize("field,value", [("startup_timeout", 0), ("stall_timeout", float("nan")), ("shutdown_grace", -1)])
def test_invalid_bounds_rejected_without_process(field, value):
    with pytest.raises(ValueError):
        run_supervised(MODULE, "completed", **{field: value})


if __name__ == "__main__" and len(sys.argv) == 4 and sys.argv[1] == "--signal-harness":
    result = run_supervised(MODULE, "native_hang", args=(sys.argv[2],), startup_timeout=3, stall_timeout=1, shutdown_grace=0.05)
    Path(sys.argv[3]).write_text(json.dumps(result))
