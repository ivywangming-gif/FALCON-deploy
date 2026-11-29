"""Independent SDK scope tests; synthetic boundaries and native DDS separated.

The native cases run in fresh isolated loopback processes. They do not use
robot topics, a physical plant, C++ mocks as native proof, or a stress workload.
"""

import copy
import ctypes as ct
import importlib
import json
import os
from pathlib import Path
import subprocess
import sys
import time
from types import SimpleNamespace

import numpy as np
import pytest


ROOT = Path(__file__).resolve().parents[1]
NATIVE = Path(os.environ.get("FALCON_LOCAL_PREFIX", ROOT / ".local")) / "cyclonedds"
if NATIVE.is_dir():
    os.environ.setdefault("CYCLONEDDS_HOME", str(NATIVE))
sys.path.insert(0, str(ROOT))

# Standalone native child execution needs the reviewed project/native paths set
# before imports. Importing this module still initializes no DDS participant.
backend = importlib.import_module("sim2real.minimal.sdk_backend")
load_config = importlib.import_module("sim2real.minimal.config").load_config
StateReceiver = importlib.import_module("sim2real.minimal.state").StateReceiver


def fake_publisher(write=None, matched=None, *, ready=True):
    publisher = object.__new__(backend.BoundedPublisher)
    publisher.closed = publisher.revoked = False
    publisher.ready = ready
    publisher.reason = ""
    publisher.last_write = None
    publisher.calls = []
    publisher.channel = SimpleNamespace(CloseWriter=lambda: None)

    def raw_write(message):
        publisher.calls.append(message)
        if write:
            return write(message)

    publisher.raw = SimpleNamespace(write=raw_write)
    publisher.matched = matched or (lambda: 1)
    return publisher


def memory_transport(config, publisher):
    """Use the production send method with synthetic native writer boundary."""
    robot = object.__new__(backend.PythonSdkTransport)
    robot.config = config
    robot.closed = robot.revoked = False
    robot.control_confirmed = True
    robot.reason = ""
    robot.total_sent = robot.state_received = 0
    robot.last_accepted_target = robot.remote = None
    robot._control_client = None
    robot.permit = None
    robot.receiver = StateReceiver(config)
    robot.command_pub = publisher
    robot.publishers, robot.subscribers = [publisher], []
    return robot


def feed(robot, tick=20):
    data = np.zeros((1, 141))
    data[0, 3] = 1
    data[0, 7:36] = robot.config["DEFAULT_DOF_ANGLES"]
    return robot.receiver.ingest(data, tick=tick, mode_machine=5)


def same(actual, expected):
    if isinstance(expected, dict):
        assert actual.keys() == expected.keys()
        for key, value in expected.items():
            same(actual[key], value)
    elif isinstance(expected, (list, tuple)):
        assert len(actual) == len(expected)
        for index, second in enumerate(expected):
            same(actual[index], second)
    elif isinstance(expected, np.ndarray):
        np.testing.assert_array_equal(actual, expected)
    else:
        assert actual == expected


def test_selection_metadata_imports_no_native_sdk_or_cpp():
    source = """import sys
from sim2real.minimal.sdk_backend import backend_info
assert backend_info('cpp_sdk')['status']=='IMPLEMENTED'
assert backend_info('python_sdk')['real_motion_authorized'] is False
assert not any(n.startswith(('unitree_sdk2py','cyclonedds','unitree_sdk2_python')) for n in sys.modules)
"""
    child = subprocess.run(
        [sys.executable, "-c", source],
        cwd=ROOT,
        env={**os.environ, "PYTHONPATH": str(ROOT)},
        capture_output=True,
        text=True,
        timeout=10,
    )
    assert child.returncode == 0, child.stdout + child.stderr


def test_real_and_readonly_locked_for_both_backends_before_constructor(monkeypatch):
    constructed = []
    monkeypatch.setattr(
        backend, "PythonSdkTransport", lambda config: constructed.append(config)
    )
    for mode in ("real", "real-readonly"):
        for name in ("python_sdk", "cpp_sdk"):
            with pytest.raises(PermissionError):
                backend.create_transport({}, name, mode=mode)
    assert not constructed


def test_cpp_missing_dependency_never_falls_back(monkeypatch):
    calls = []
    monkeypatch.setattr(backend, "_python_api", lambda: calls.append("python"))
    monkeypatch.setattr(
        backend, "PythonSdkTransport", lambda config: calls.append("fallback")
    )

    def unavailable(config, **kwargs):
        calls.append("cpp")
        raise backend.BackendUnavailable("native dependency unavailable")

    monkeypatch.setattr(backend, "CppSdkTransport", unavailable)
    with pytest.raises(backend.BackendUnavailable, match="native dependency"):
        backend.create_transport({}, "cpp_sdk")
    assert calls == ["cpp"]


def test_unknown_backend_never_falls_back(monkeypatch):
    calls = []
    monkeypatch.setattr(
        backend, "PythonSdkTransport", lambda config: calls.append(config)
    )
    with pytest.raises(ValueError, match="unknown"):
        backend.create_transport({}, "typo")
    assert not calls


def test_installed_channel_source_mismatch_fails_closed(monkeypatch):
    monkeypatch.setattr(backend, "CHANNEL_SHA256", "0" * 64)
    with pytest.raises(backend.BackendUnavailable, match="source differs"):
        backend._python_api()


@pytest.mark.parametrize("state", ["not_ready", "revoked"])
def test_unready_or_revoked_never_enters_native(state):
    publisher = fake_publisher(ready=state != "not_ready")
    publisher.revoked = state == "revoked"
    assert publisher.write(object(), deadline=time.monotonic() + 1) is False
    assert not publisher.calls and not publisher.last_write["native_called"]


def test_known_match_loss_latches_and_reconnect_never_replays():
    count = [0]
    publisher = fake_publisher(matched=lambda: count[0])
    assert publisher.write("old", deadline=time.monotonic() + 1) is False
    assert publisher.revoked and "lost" in publisher.reason
    count[0] = 1
    assert publisher.wait_ready(0) is False
    assert publisher.write("new", deadline=time.monotonic() + 1) is False
    assert publisher.calls == []


@pytest.mark.parametrize("deadline", [float("nan"), -1.0])
def test_invalid_or_expired_deadline_latches_before_native(deadline):
    publisher = fake_publisher()
    assert publisher.write(object(), deadline=deadline) is False
    assert publisher.revoked and publisher.calls == []


def test_deadline_expiring_during_status_query_never_enters_native(monkeypatch):
    clock = SimpleNamespace(now=10.0)

    def match():
        clock.now = 10.02
        return 1

    monkeypatch.setattr(
        backend,
        "time",
        SimpleNamespace(monotonic=lambda: clock.now, perf_counter=time.perf_counter),
    )
    publisher = fake_publisher(matched=match)
    assert publisher.write(object(), deadline=10.01) is False
    assert not publisher.calls and publisher.revoked
    assert "final SDK gate" in publisher.reason


@pytest.mark.parametrize("boundary", ["status", "write"])
def test_native_status_or_write_exception_latches_without_retry(boundary):
    def fail(_message=None):
        raise OSError("injected native failure")

    publisher = fake_publisher(
        write=fail if boundary == "write" else None,
        matched=fail if boundary == "status" else None,
    )
    assert publisher.write(object(), deadline=time.monotonic() + 1) is False
    assert publisher.revoked and "injected native failure" in publisher.reason
    expected = 1 if boundary == "write" else 0
    assert len(publisher.calls) == expected
    for _ in range(2):
        assert publisher.write(object(), deadline=time.monotonic() + 1) is False
    assert len(publisher.calls) == expected


def test_late_native_acceptance_kept_true_for_engine_accounting(monkeypatch):
    clock = SimpleNamespace(now=10.0)

    def write(_message):
        clock.now = 10.03

    monkeypatch.setattr(
        backend,
        "time",
        SimpleNamespace(monotonic=lambda: clock.now, perf_counter=time.perf_counter),
    )
    publisher = fake_publisher(write=write)
    assert publisher.write(object(), deadline=10.02) is True
    assert publisher.last_write["accepted"] is True
    assert publisher.last_write["completed_after_deadline"] is True
    assert len(publisher.calls) == 1


def test_match_check_to_write_race_is_not_claimed_atomic():
    count = [1]

    def write(_message):
        count[0] = 0  # native success can coexist with loss after final query

    publisher = fake_publisher(write=write, matched=lambda: count[0])
    assert publisher.write(object(), deadline=time.monotonic() + 1) is True
    assert count[0] == 0 and publisher.last_write["accepted"] is True
    assert publisher.write(object(), deadline=time.monotonic() + 1) is False
    assert len(publisher.calls) == 1 and publisher.revoked


def test_stale_feedback_revokes_transport_and_valid_frame_cannot_restore():
    from dataclasses import replace

    config = load_config()
    publisher = fake_publisher()
    robot = memory_transport(config, publisher)
    try:
        state = replace(feed(robot), received_at=time.monotonic() - 0.061)
        assert robot.send(config["DEFAULT_DOF_ANGLES"], state) is False
        assert robot.revoked and not robot.control_confirmed
        assert robot.send(config["DEFAULT_DOF_ANGLES"], feed(robot, 40)) is False
        assert publisher.calls == [] and robot.total_sent == 0
    finally:
        robot.close()


def test_wireless_snapshot_is_immutable_and_invalid_frame_latches():
    robot = memory_transport(load_config(), fake_publisher())
    try:
        frame = SimpleNamespace(keys=7, lx=0.1, ly=0.2, rx=0.3, ry=0.4)
        robot._on_wireless(frame)
        snapshot = robot.remote
        assert isinstance(snapshot, tuple) and isinstance(snapshot[1], tuple)
        frame.keys, frame.lx = 99, 0.9
        assert robot.remote == snapshot and snapshot[0] == 7 and snapshot[1][0] == 0.1
        frame.lx = float("nan")
        robot._on_wireless(frame)
        assert robot.revoked and not robot.control_confirmed
        frame.lx = 0
        robot._on_wireless(frame)
        assert robot.revoked and not robot.control_confirmed
    finally:
        robot.close()


def test_publisher_close_drops_raw_reference_and_is_idempotent():
    publisher = fake_publisher()
    calls = []

    def close():
        assert publisher.raw is None
        calls.append("closed")

    publisher.channel = SimpleNamespace(CloseWriter=close)
    publisher.close()
    publisher.close()
    assert calls == ["closed"] and publisher.closed
    assert publisher.write(object(), deadline=time.monotonic() + 1) is False


def test_closed_transport_callbacks_cannot_mutate_state_or_wireless_snapshot():
    robot = memory_transport(load_config(), fake_publisher())
    frame = SimpleNamespace(keys=7, lx=0.1, ly=0.2, rx=0.3, ry=0.4)
    state = feed(robot)
    robot._on_wireless(frame)
    remote = robot.remote
    count = robot.state_received
    robot.close()
    # Invalid object would fail any attempted decode, proving an early return.
    robot._on_state(object())
    frame.keys, frame.lx = 99, 0.9
    robot._on_wireless(frame)
    assert robot.receiver.snapshot() is state
    assert robot.remote is remote and robot.state_received == count
    assert robot.closed and not robot.control_confirmed


def test_transport_cleanup_attempts_all_resources_after_one_close_failure():
    robot = memory_transport(load_config(), fake_publisher())
    calls = []

    def fail_close():
        calls.append("publisher_failure")
        raise RuntimeError("injected close failure")

    robot.publishers = [
        SimpleNamespace(close=lambda: calls.append("publisher_ok")),
        SimpleNamespace(close=fail_close),
    ]
    robot.subscribers = [SimpleNamespace(Close=lambda: calls.append("subscriber_ok"))]
    try:
        robot.close()
    except RuntimeError:
        pass
    assert calls == ["publisher_failure", "publisher_ok", "subscriber_ok"]
    assert robot.receiver.closed and robot.closed and not robot.control_confirmed


def test_command_match_authority_does_not_bypass_engine_first_state_wait():
    from sim2real.minimal.engine import Engine

    class Clock:
        now = 10.0

        def __call__(self):
            return self.now

    clock = Clock()
    publisher = fake_publisher()
    robot = memory_transport(load_config(), publisher)
    engine = Engine(robot.config, robot, original_ik=False, clock=clock)
    try:
        assert robot.control_confirmed and robot.receiver.snapshot() is None
        assert engine.cycle() is None
        assert engine.phase == "WAITING" and publisher.calls == []
        clock.now += 0.51
        assert engine.cycle() is None
        assert engine.phase == "FAULT" and "first state" in engine.reason
        assert robot.total_sent == 0 and engine.history_commits == 0
        assert publisher.calls == []
    finally:
        engine.close()


@pytest.mark.parametrize("outcome", ["reject", "late_accept"])
def test_unchanged_engine_actual_onnx_transaction_at_sdk_boundary(outcome):
    from sim2real.minimal.engine import Engine

    def native(_message):
        if outcome == "reject":
            raise OSError("injected native reject")
        time.sleep(0.025)

    publisher = fake_publisher(write=native)
    robot = memory_transport(load_config(), publisher)
    engine = Engine(robot.config, robot, original_ik=False)
    try:
        feed(robot)
        engine.authorize_offline()
        engine.phase = "ACTIVE"  # isolate transaction; lifecycle separately covered
        before = copy.deepcopy(engine.core.transaction_state())
        assert engine.cycle() is None
        assert engine.phase == "FAULT" and engine.history_commits == 0
        same(engine.core.transaction_state(), before)
        assert len(publisher.calls) == 1
        assert robot.total_sent == (1 if outcome == "late_accept" else 0)
        if outcome == "late_accept":
            assert publisher.last_write["accepted"]
            assert publisher.last_write["completed_after_deadline"]
            assert robot.revoked and not robot.control_confirmed
            assert any(item["kind"] == "accepted_after_revoke" for item in engine.ring)
        for _ in range(2):
            assert engine.cycle() is None
        assert len(publisher.calls) == 1
    finally:
        engine.close()


def native_case(name):
    """Subprocess-only actual DDS cases; no simultaneous DDS tests in parent."""
    from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowState_
    from sim2real.minimal import protocol

    config = load_config()
    robot = backend.create_transport(config)
    external = []
    report = dict(
        scenario=name,
        actual_native=True,
        scope="isolated SDK transport only; not hardware or timing qualification",
        domain=protocol.SIM_DOMAIN,
        interface=robot.interface,
        code_path=str(Path(backend.__file__).resolve()),
    )

    def until(predicate, timeout=1):
        end = time.monotonic() + timeout
        while not predicate() and time.monotonic() < end:
            time.sleep(0.001)
        assert predicate()

    try:
        assert robot.interface in ("lo0", "lo") and protocol.SIM_DOMAIN == 177
        assert robot.command_pub.matched() == 0
        if name == "unmatched":
            assert robot.wait_ready(0.01) is False
            assert robot.revoked and not robot.control_confirmed
            message = protocol.build_hg(config, config["DEFAULT_DOF_ANGLES"], 5)
            started = time.perf_counter()
            assert (
                robot.command_pub.write(message, deadline=time.monotonic() + 0.02)
                is False
            )
            report["rejected_write_elapsed_s"] = time.perf_counter() - started
            assert robot.command_pub.last_write["native_called"] is False
            assert robot.total_sent == 0
            report.update(native_calls=0, local_accepted=0, latched=True)
        else:
            received = []

            def receive(message):
                received.append(message)

            peer = robot.api.channel.ChannelSubscriber(
                protocol.SIM_COMMAND_TOPIC, robot.api.LowCmd
            )
            external.append(peer)
            peer.Init(receive, 1)
            assert robot.wait_ready(1)
            state_pub = robot.make_publisher("state")
            wireless_pub = robot.make_publisher("wireless")
            assert state_pub.wait_ready(1) and wireless_pub.wait_ready(1)
            state = unitree_hg_msg_dds__LowState_()
            state.mode_machine, state.mode_pr, state.tick = 5, 0, 20
            state.imu_state.quaternion[:] = [1, 0, 0, 0]
            for joint, motor in enumerate(config["JOINT2MOTOR"]):
                state.motor_state[motor].q = config["DEFAULT_DOF_ANGLES"][joint]
            state.crc = robot.api.crc.Crc(state)
            assert state_pub.write(state, deadline=time.monotonic() + 0.02)
            until(lambda: robot.receiver.snapshot() is not None)
            snapshot = robot.receiver.snapshot()
            assert snapshot.valid and snapshot.tick == 20
            lower = np.array(config["motor_pos_lower_limit_list"])
            upper = np.array(config["motor_pos_upper_limit_list"])
            target = (lower + upper) / 2 + np.arange(29) * 0.0001
            assert len(set(target)) == 29
            assert robot.send(target, snapshot)
            until(lambda: len(received) == 1)
            message = received[0]
            assert robot.api.crc.Crc(message) == message.crc
            assert protocol.validate_hg(config, message, 5)
            np.testing.assert_array_equal(
                robot.last_accepted_target, np.asarray(target, dtype=np.float32)
            )
            np.testing.assert_array_equal(
                [message.motor_cmd[i].q for i in config["JOINT2MOTOR"]],
                np.asarray(target, dtype=np.float32),
            )
            assert message.mode_pr == 0 and message.mode_machine == 5
            assert all(
                m.mode == 0 and not any((m.q, m.dq, m.tau, m.kp, m.kd, m.reserve))
                for m in message.motor_cmd[29:]
            )
            wireless = robot.api.Wireless(
                lx=0.125, ly=-0.25, rx=0.375, ry=-0.5, keys=37
            )
            assert wireless_pub.write(wireless, deadline=time.monotonic() + 0.02)
            until(lambda: robot.remote is not None)
            remote = robot.remote
            wireless.lx, wireless.keys = 0.9, 1
            assert robot.remote == remote and remote[0] == 37
            np.testing.assert_array_equal(remote[1], (0.125, -0.25, 0.375, -0.5))
            peer.Close()
            external.remove(peer)
            until(lambda: robot.command_pub.matched() == 0)
            state.tick += 20
            state.crc = robot.api.crc.Crc(state)
            assert state_pub.write(state, deadline=time.monotonic() + 0.02)
            until(lambda: robot.receiver.snapshot().tick == 40)
            assert robot.send(target, robot.receiver.snapshot()) is False
            assert robot.revoked and robot.total_sent == 1
            assert robot.command_pub.last_write["native_called"] is False
            time.sleep(0.025)
            restored = []
            peer = robot.api.channel.ChannelSubscriber(
                protocol.SIM_COMMAND_TOPIC, robot.api.LowCmd
            )
            external.append(peer)
            peer.Init(lambda message: restored.append(message), 1)
            until(lambda: robot.command_pub.matched() > 0)
            assert robot.wait_ready(0.01) is False
            assert robot.send(target, robot.receiver.snapshot()) is False
            time.sleep(0.03)
            assert restored == []
            handles = [p.raw._ref for p in robot.publishers]
            api = robot.api
            robot.close()
            codes = []
            for handle in handles:
                status = api.dds.publication_matched_status()
                codes.append(api.native_status.matched(handle, ct.byref(status)))
            assert all(code < 0 for code in codes)
            report.update(
                received=1,
                local_accepted=1,
                mapped_joints=29,
                spare_slots=6,
                crc_and_modes_valid=True,
                wireless_immutable=True,
                loss_latched=True,
                reconnect_received=0,
                native_handles_after_close=codes,
            )
        report["status"] = "PASS"
        return report
    finally:
        for peer in external:
            peer.Close()
        robot.close()


@pytest.mark.parametrize("scenario", ["unmatched", "matched_loss_reconnect"])
def test_actual_isolated_sdk_transport_in_fresh_process(scenario):
    child = subprocess.run(
        [sys.executable, str(Path(__file__).resolve()), "--native-case", scenario],
        cwd=ROOT,
        env={**os.environ, "PYTHONPATH": str(ROOT)},
        capture_output=True,
        text=True,
        timeout=15,
    )
    assert child.returncode == 0, child.stdout + child.stderr
    reports = [
        json.loads(line.split("=", 1)[1])
        for line in child.stdout.splitlines()
        if line.startswith("NATIVE_RESULT=")
    ]
    assert len(reports) == 1 and reports[0]["status"] == "PASS"
    (ROOT / "evidence" / ("independent-native-" + scenario + ".json")).write_text(
        json.dumps(reports[0], indent=2) + "\n"
    )


if __name__ == "__main__" and len(sys.argv) == 3 and sys.argv[1] == "--native-case":
    print("NATIVE_RESULT=" + json.dumps(native_case(sys.argv[2])))
