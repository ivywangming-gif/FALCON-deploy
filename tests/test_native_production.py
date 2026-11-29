"""Real SDK production-core tests, never Python fakes presented as native proof.

Run serially on Linux inside a network namespace with only lo enabled:
  FALCON_NATIVE_TESTS=1 scripts/test.sh tests/test_native_production.py
Native absence is an explicit skip outside that opt-in job; the validation job
must check its collected/passed count, not interpret skips as Native verified.
Every communication test uses a fresh CLI process plus a separate native peer.
"""

from __future__ import annotations

import importlib.util
import json
import os
from pathlib import Path
import platform
import subprocess
import sys

import pytest

ROOT = Path(__file__).resolve().parents[1]
TOOL = ROOT / "scripts/profile_production.py"
AVAILABLE = (
    platform.system() == "Linux"
    and importlib.util.find_spec("falcon_sdk2_native") is not None
)
ENABLED = os.environ.get("FALCON_NATIVE_TESTS") == "1"
pytestmark = pytest.mark.skipif(
    not (AVAILABLE and ENABLED),
    reason="requires explicit isolated Linux native test job (FALCON_NATIVE_TESTS=1)",
)


def environment():
    from scripts.profile_production import isolated_environment

    return {**isolated_environment(), "FALCON_NATIVE_TESTS": "1"}


def execute(tmp_path, case="healthy", seconds=0.6, scenario="hold", backend="cpp_sdk"):
    label = "native-" + case + "-" + backend
    output = tmp_path / label
    completed = subprocess.run(
        [
            sys.executable,
            str(TOOL),
            "--backend",
            backend,
            "--seconds",
            str(seconds),
            "--output-dir",
            str(output),
            "--label",
            label,
            "--case",
            case,
            "--scenario",
            scenario,
        ],
        cwd=ROOT,
        env=environment(),
        capture_output=True,
        text=True,
        timeout=seconds + 50,
    )
    summary = output / (label + ".summary.json")
    assert summary.exists(), completed.stdout + completed.stderr
    value = json.loads(summary.read_text())
    value["_stdout"], value["_stderr"], value["_exitcode"] = (
        completed.stdout,
        completed.stderr,
        completed.returncode,
    )
    assert value.get("peer_exit") == 0, value
    assert value["peer"]["native_actual_peer"] is True
    assert value["peer"]["closed"] is True
    assert value["peer"]["standard_robot_topics_used"] is False
    assert value["peer"]["error"] is None, value
    return value


def load_artifact(report, kind):
    return json.loads(Path(report["artifacts"][kind]).read_text())


def result(report):
    return (report.get("supervisor") or {}).get("result") or {}


def test_native_hg_bytes_crc_all_29_indices_and_python_cdr(tmp_path):
    output = tmp_path / "hg-reference.json"
    child = subprocess.run(
        [sys.executable, str(TOOL), "--layout-case", str(output)],
        cwd=ROOT,
        env=environment(),
        capture_output=True,
        text=True,
        timeout=15,
    )
    assert child.returncode == 0, child.stdout + child.stderr
    report = json.loads(output.read_text())
    assert report["status"] == "PASS" and report["byte_equal"]
    assert report["distinct_targets"] == 29 and report["slot_count"] == 35
    assert report["python_crc"] == report["native_crc"]
    assert report["spares_zero"] and report["cdr_roundtrip"]
    assert report["dds_initialized"] is False


def test_native_actual_sdk_to_formal_core_hold_ik_onnx_and_cleanup(tmp_path):
    report = execute(tmp_path)
    actual = result(report)
    assert actual.get("status") == "PASS", report
    assert report["supervisor"]["status"] == "COMPLETED", report
    assert report["supervisor"]["child_alive"] is False
    assert actual["production_entry"] and actual["isolated"]
    assert actual["sent"] == actual["history_commits"] > 0
    assert actual["phases"].get("HOLD", 0) > 0
    assert report["profile"]["original_ik"] and report["profile"]["original_onnx"]
    assert report["profile"]["cycle_budget_s"] == 0.02
    peer = load_artifact(report, "peer")
    assert peer["received_sequence"] > 0
    for packet in peer["commands"]:
        assert (
            packet["crc_ok"] and packet["mode_machine"] == 5 and packet["mode_pr"] == 0
        )
        assert packet["mode"] == [1] * 29 + [0] * 6
        for field in ("q", "dq", "kp", "kd", "tau"):
            assert packet[field][29:] == [0] * 6
    profile = load_artifact(report, "profile")
    assert profile["metrics"]["crc_s"]["count"] > 0
    assert profile["metrics"]["sdk_raw_write_s"]["count"] > 0
    assert profile["outcomes"].get("successful", 0) > 0
    assert profile["outcomes"].get("failed", 0) == 0
    assert (
        sum(profile["outcomes"].values())
        == profile["cycle_count"]
        == len(profile["cycles"])
    )
    assert {row["outcome"] for row in profile["cycles"]} <= {"successful", "skipped"}


def test_native_formal_initialize_ready_policy_walk_pause_lifecycle(tmp_path):
    report = execute(tmp_path, seconds=15, scenario="lifecycle")
    actual = result(report)
    assert actual.get("status") == "PASS", report
    assert all(
        actual["phases"].get(phase, 0) > 0
        for phase in ("HOLD", "INITIALIZING", "READY", "ACTIVE")
    ), actual
    assert actual["inputs_applied"] == 8
    rows = load_artifact(report, "profile")["cycles"]
    assert max(row["commits"] for row in rows) >= 501
    assert any(row["phase_after"] == "ACTIVE" for row in rows)
    # Actual production trace contains the original inputs and per-cycle actions.
    trace = [
        json.loads(line)
        for line in Path(report["artifacts"]["trace"]).read_text().splitlines()
    ]
    cycles = [r for r in trace if r.get("kind") == "cycle"]
    assert any(r.get("init_count") == 501 for r in cycles)
    assert any(r.get("phase") == "ACTIVE" and len(r["input"][0]) == 575 for r in cycles)
    assert any(r.get("takeover_delta_rad") is not None for r in cycles)
    raw = [r for r in trace if r.get("kind") == "raw_input"]
    kinds = [c["kind"] for r in raw for c in r.get("commands", [])]
    assert kinds == [
        "initialize",
        "policy",
        "stand",
        "velocity",
        "pause",
        "stand",
        "velocity",
        "pause",
    ]


@pytest.mark.parametrize("case", ["missing", "crc"])
def test_native_no_valid_first_state_never_publishes_command(tmp_path, case):
    report = execute(tmp_path, case=case, seconds=0.8)
    assert not report["passed_full_window"]
    assert report["peer"]["received_sequence"] == 0
    assert not result(report) or result(report).get("status") == "FAIL"
    profile = load_artifact(report, "profile")
    assert profile["cycle_count"] == 0
    assert profile["exception"] is not None


@pytest.mark.parametrize(
    "case", ["state-loss", "remote-loss", "nan", "duplicate", "remote-invalid"]
)
def test_native_fault_revokes_stops_and_feedback_recovery_cannot_resume(tmp_path, case):
    report = execute(tmp_path, case=case, seconds=1.2)
    actual = result(report)
    assert actual.get("status") == "FAIL", report
    assert actual["failed_cycles"] == 1
    assert actual["sent"] > 0
    assert not report["passed_full_window"]
    profile = load_artifact(report, "profile")
    assert profile["outcomes"].get("failed") == 1
    assert profile["cycles"][-1]["phase_after"] == "FAULT"
    assert "failure_elapsed_s" in profile["cycles"][-1]["timing"]
    peer = load_artifact(report, "peer")
    # The peer resumes valid feedback at 0.60s; production has permanently closed
    # after its fault. In-flight acceptance is not represented as recallable.
    assert peer["received_sequence"] <= actual["sent"]
    assert all(
        packet["received_at"] - peer["control_start"] < 0.60
        for packet in peer["commands"]
    ), peer["commands"][-2:]
    assert report["supervisor"]["child_alive"] is False
