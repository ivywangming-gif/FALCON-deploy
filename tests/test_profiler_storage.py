"""Sampler storage/export tests only; these are not Native SDK evidence."""

from array import array
import gc
import hashlib
import json
import threading
import time
from types import SimpleNamespace

import pytest

from scripts import profile_production as profile


def capture_report(rows):
    return dict(
        cycle_count=len(rows),
        cycles=[json.dumps(row) for row in rows],
        raw_seconds={
            "complete_cycle_s": array("d", [0.003, 0.031]),
            "empty_metric": array("d"),
            "unicode/指标": array("d", [0.0001]),
        },
        outcomes={"successful": 1, "failed": 1},
        over_20ms=1,
        garbage_collection_events=[
            dict(
                started_at=10.0,
                duration_s=0.026,
                thread_cpu_s=0.025,
                generation=2,
                thread_id=12,
                collected=0,
                uncollectable=0,
            )
        ],
        definitions={"scope": "sampler unit test; no DDS"},
    )


def test_capture_stream_preserves_full_failure_rows_and_metric_schema(
    tmp_path, monkeypatch
):
    rows = [
        dict(index=0, operations={"x": [0.001, 0.002]}, outcome="successful"),
        dict(
            index=1,
            operations={"x": [0.031]},
            outcome="failed",
            reason='quote " / 换行\n',
            native_receipt={"accepted": False, "reason": "deadline expired"},
        ),
    ]
    capture, target = tmp_path / "capture.zip", tmp_path / "profile.json"
    profile.write_profile_capture(capture, capture_report(rows))
    # Final export must decode just metadata, never retained per-cycle rows.
    original = profile.json.loads
    calls = []

    def metadata_only(value, *args, **kwargs):
        calls.append(value)
        assert "capture_storage" in (
            value.decode() if isinstance(value, bytes) else value
        )
        return original(value, *args, **kwargs)

    with monkeypatch.context() as patch:
        patch.setattr(profile.json, "loads", metadata_only)
        profile.finish_profile_capture(capture, target)
    assert len(calls) == 1
    result = json.loads(target.read_text())
    assert result["cycles"] == rows
    assert result["raw_seconds"]["complete_cycle_s"] == [0.003, 0.031]
    assert result["raw_seconds"]["empty_metric"] == []
    assert result["raw_seconds"]["unicode/指标"] == [0.0001]
    assert result["outcomes"] == {"successful": 1, "failed": 1}
    assert result["over_20ms"] == 1
    assert result["metrics"]["complete_cycle_s"]["max_ms"] == 31
    assert result["metrics"]["garbage_collection_pause_s"]["max_ms"] == 26
    assert (
        result["garbage_collection_events"]
        == capture_report(rows)["garbage_collection_events"]
    )


def test_profile_export_never_overwrites_or_hides_incomplete_capture(tmp_path):
    capture, target = tmp_path / "capture.zip", tmp_path / "profile.json"
    report = capture_report([{"index": 0}, {"index": 1}])
    profile.write_profile_capture(capture, report)
    fingerprint = hashlib.sha256(capture.read_bytes()).hexdigest()
    profile.finish_profile_capture(capture, target)
    with pytest.raises(FileExistsError):
        profile.finish_profile_capture(capture, target)
    assert hashlib.sha256(capture.read_bytes()).hexdigest() == fingerprint
    broken_capture = tmp_path / "broken.zip"
    broken_target = tmp_path / "broken.json"
    report["cycle_count"] = 3
    profile.write_profile_capture(broken_capture, report)
    with pytest.raises(ValueError, match="row count"):
        profile.finish_profile_capture(broken_capture, broken_target)
    assert not broken_target.exists()
    assert broken_target.with_name(broken_target.name + ".partial").exists()
    assert broken_capture.exists()


def fake_engine():
    return SimpleNamespace(
        robot=SimpleNamespace(total_sent=0, last_write=None, backend="cpp_sdk"),
        phase="HOLD",
        reason="",
        history_commits=0,
        last_timing={},
    )


def test_control_retains_atomic_rows_double_buffers_and_all_cycle_outcomes():
    m = profile.Measurements({"backend": "cpp_sdk"})
    enabled, threshold = gc.isenabled(), gc.get_threshold()
    engine = fake_engine()
    choices = iter(("successful", "skipped", "failed"))

    def original(engine, **kwargs):
        assert kwargs["budget"] is True
        choice = next(choices)
        m.add("component_s", 0.001)
        engine.last_timing = {"state_read_s": 0.00002}
        if choice == "successful":
            engine.robot.total_sent += 1
            engine.history_commits += 1
            engine.robot.last_write = dict(
                accepted=True, build_ns=1000, crc_ns=2000, write_ns=3000
            )
        elif choice == "failed":
            engine.phase = "FAULT"
            engine.reason = "unit test native boundary rejected"
            engine.last_timing["failure_elapsed_s"] = 0.004

    wrapped = m.cycle_wrapper(original)
    for _ in range(3):
        wrapped(engine, budget=True, started_at=time.perf_counter())
    assert all(type(row) is str and not gc.is_tracked(row) for row in m.rows)
    assert all(
        type(values) is array and values.typecode == "d" for values in m.values.values()
    )
    rows = [json.loads(row) for row in m.rows]
    assert [row["outcome"] for row in rows] == ["successful", "skipped", "failed"]
    assert rows[-1]["reason"] == engine.reason
    assert "failure_elapsed_s" in rows[-1]["timing"]
    assert dict(m.outcomes) == {"successful": 1, "skipped": 1, "failed": 1}
    assert m.last_started_at == rows[-1]["started_at"]
    assert len(m.values["sampler_encode_s"]) == 3
    assert len(m.values["complete_with_sampler_s"]) == 3
    assert len(m.values["crc_s"]) == 1  # no stale receipt reuse on skipped/failed calls
    assert gc.isenabled() == enabled and gc.get_threshold() == threshold


def test_json_encoding_cost_remains_inside_production_call_boundary(monkeypatch):
    m = profile.Measurements({"backend": "cpp_sdk"})
    engine = fake_engine()
    encode = profile.json.dumps

    def measured_encode(value, *args, **kwargs):
        if isinstance(value, dict) and "index" in value:
            time.sleep(0.004)
        return encode(value, *args, **kwargs)

    monkeypatch.setattr(profile.json, "dumps", measured_encode)

    def original(engine, **_):
        engine.robot.total_sent += 1
        engine.history_commits += 1

    started = time.perf_counter()
    m.cycle_wrapper(original)(engine, budget=True, started_at=started)
    production_boundary = time.perf_counter() - started  # run_session measures here
    row = json.loads(m.rows[0])
    assert m.values["sampler_encode_s"][0] >= 0.004
    assert m.values["complete_with_sampler_s"][0] >= row["complete_cycle_s"] + 0.003
    assert production_boundary >= m.values["complete_with_sampler_s"][0]


def test_gc_observer_keeps_generation_thread_cpu_and_collection_counts():
    m = profile.Measurements({"backend": "cpp_sdk"})
    m.started = time.monotonic()
    enabled, threshold = gc.isenabled(), gc.get_threshold()
    gc.callbacks.append(m.gc_callback)
    try:
        gc.collect(0)  # observation fixture only, never added to a control loop
    finally:
        gc.callbacks.remove(m.gc_callback)
    assert m.gc_events
    event = m.gc_events[-1]
    assert set(event) == {
        "started_at",
        "duration_s",
        "thread_cpu_s",
        "generation",
        "thread_id",
        "collected",
        "uncollectable",
    }
    assert event["generation"] == 0 and event["thread_id"] == threading.get_ident()
    assert event["duration_s"] >= 0 and event["thread_cpu_s"] >= 0
    assert gc.isenabled() == enabled and gc.get_threshold() == threshold


def test_rejected_native_receipt_counts_only_stages_that_executed():
    m = profile.Measurements({"backend": "cpp_sdk"})
    engine = fake_engine()
    receipt = dict(
        accepted=False,
        native_called=False,
        build_ns=1200,
        crc_ns=0,
        write_ns=0,
        reason="deadline rejected before Write",
    )

    def rejected(engine, **_):
        engine.robot.last_write = receipt.copy()
        engine.phase = "FAULT"
        engine.reason = receipt["reason"]

    m.cycle_wrapper(rejected)(engine, started_at=time.perf_counter())
    row = json.loads(m.rows[0])
    assert row["native_receipt"] == receipt
    assert row["outcome"] == "failed"
    assert list(m.values["lowcmd_build_excluding_crc_s"]) == [1200 / 1e9]
    assert "crc_s" not in m.values
    assert "sdk_raw_write_s" not in m.values


def test_peer_compact_report_preserves_atomic_hg_vectors_and_all_samples(tmp_path):
    packet = dict(sequence=7, mode_machine=5, crc_ok=True, time=10.0, age=1.0)
    for index, key in enumerate(("q", "dq", "kp", "kd", "tau", "mode")):
        packet[key] = [index + joint / 100 for joint in range(35)]
    expected = json.loads(json.dumps(packet))
    commands = []
    enabled, thresholds = gc.isenabled(), gc.get_threshold()
    duration = profile.retain_peer_command(commands, packet)
    packet["q"][0] = 99.0  # Later native snapshots cannot alter retained frames.
    assert type(commands[0]) is str and not gc.is_tracked(commands[0])
    arrays = dict(
        raw_interval_s=array("d", [0.02, 0.021]),
        raw_sampler_encode_s=array("d", [duration]),
        raw_loop_work_s=array("d", [0.001, 0.002]),
    )
    target = tmp_path / "peer.json"
    metadata = dict(
        closed=True,
        error=None,
        received_sequence=7,
        feedback_publish_interval=profile.stats(arrays["raw_interval_s"]),
    )
    profile.write_peer_report(target, metadata, commands, arrays)
    restored = json.loads(target.read_text())
    assert restored["commands"] == [expected]
    assert all(restored[name] == values.tolist() for name, values in arrays.items())
    assert all(restored[name] == value for name, value in metadata.items())
    assert gc.isenabled() == enabled and gc.get_threshold() == thresholds
    with pytest.raises(FileExistsError):
        profile.write_peer_report(target, metadata, commands, arrays)


def test_peer_observation_keeps_encoding_cost_and_gc_without_threshold_changes(
    monkeypatch,
):
    encode = profile.json.dumps

    def slow_encode(value, *args, **kwargs):
        time.sleep(0.004)
        return encode(value, *args, **kwargs)

    monkeypatch.setattr(profile.json, "dumps", slow_encode)
    assert profile.retain_peer_command([], {"sequence": 1}) >= 0.004
    events = []
    callback = profile.peer_gc_observer(events)
    enabled, thresholds = gc.isenabled(), gc.get_threshold()
    gc.callbacks.append(callback)
    try:
        gc.collect(0)  # Diagnostic fixture only; never in a feedback loop.
    finally:
        gc.callbacks.remove(callback)
    assert events[-1]["generation"] == 0
    assert events[-1]["thread_id"] == threading.get_ident()
    assert events[-1]["duration_s"] >= 0 and events[-1]["thread_cpu_s"] >= 0
    assert gc.isenabled() == enabled and gc.get_threshold() == thresholds
