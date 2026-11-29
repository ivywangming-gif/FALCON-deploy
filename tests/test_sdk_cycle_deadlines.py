"""Absolute production-cycle deadlines; explicit fixtures, no DDS or robot."""

from types import SimpleNamespace

import numpy as np
import pytest

from sim2real.minimal import engine as engine_module
from sim2real.minimal import sdk_backend as sdk
from sim2real.minimal.config import load_config
from sim2real.minimal.engine import Engine, MemoryRobot


def adapter_fixture(backend, monkeypatch, boundary=None):
    now = [100.0]
    monkeypatch.setattr(
        sdk,
        "time",
        SimpleNamespace(monotonic=lambda: now[0], perf_counter=lambda: now[0]),
    )
    config = load_config()
    snapshot = SimpleNamespace(
        valid=True, received_at=100.0, sequence=1, mode_machine=5
    )
    cls = sdk.PythonSdkTransport if backend == "python_sdk" else sdk.CppSdkTransport
    robot = object.__new__(cls)
    robot.mode, robot.config = "loopback-dds", config
    robot.closed = robot.revoked = False
    robot.control_confirmed = True
    robot.total_sent, robot.last_accepted_target, robot.reason = 0, None, ""
    robot.receiver = SimpleNamespace(snapshot=lambda: snapshot)
    calls = []
    if backend == "python_sdk":
        publisher = object.__new__(sdk.BoundedPublisher)
        publisher.closed = publisher.revoked = False
        publisher.ready, publisher.reason = True, ""
        publisher.raw = SimpleNamespace(write=lambda message: calls.append(message))

        def match():
            if boundary == "match":
                now[0] += 0.015
            return 1

        publisher.matched = match
        robot.command_pub = publisher

        def build(*args):
            if boundary == "build":
                now[0] += 0.015
            return SimpleNamespace(
                motor_cmd=[SimpleNamespace(q=q) for q in config["DEFAULT_DOF_ANGLES"]]
            )

        monkeypatch.setattr(sdk.protocol, "build_hg", build)
    else:
        robot._kp = np.asarray(config["MOTOR_KP"], dtype=np.float32)
        robot._kd = np.asarray(config["MOTOR_KD"], dtype=np.float32)
        robot._zero, robot.last_write = [0.0] * 29, None
        original_vec = sdk.protocol.vec

        def vec(value, name):
            result = original_vec(value, name)
            if boundary == "build" and name == "command q":
                now[0] += 0.015
            return result

        monkeypatch.setattr(sdk.protocol, "vec", vec)

        def send(q, dq, kp, kd, tau, machine, pr, deadline, source):
            # This is a boundary fixture, not Native verification. The real C++
            # gate independently checks monotonic now against this exact value.
            calls.append(dict(deadline_ns=deadline, now=now[0]))
            return dict(
                accepted=False,
                native_called=False,
                reason="command deadline expired before native Write",
            )

        robot.native = SimpleNamespace(send=send, revoke=lambda reason: None)
    return robot, snapshot, now, calls


@pytest.mark.parametrize("boundary", ["build", "match"])
def test_python_build_or_match_cannot_renew_engine_deadline(monkeypatch, boundary):
    robot, snapshot, now, calls = adapter_fixture("python_sdk", monkeypatch, boundary)
    assert (
        robot.send_before(robot.config["DEFAULT_DOF_ANGLES"], snapshot, 100.01) is False
    )
    assert now[0] == 100.015
    assert calls == [] and robot.total_sent == 0
    assert robot.revoked and not robot.control_confirmed
    assert robot.command_pub.last_write["native_called"] is False


def test_cpp_build_preserves_absolute_deadline_at_native_boundary(monkeypatch):
    robot, snapshot, now, calls = adapter_fixture("cpp_sdk", monkeypatch, "build")
    assert (
        robot.send_before(robot.config["DEFAULT_DOF_ANGLES"], snapshot, 100.01) is False
    )
    assert now[0] == 100.015
    assert calls == [dict(deadline_ns=100010000000, now=100.015)]
    assert robot.last_write["native_called"] is False
    assert robot.total_sent == 0 and robot.revoked and not robot.control_confirmed


def test_python_late_accept_preserves_ledger_and_revokes(monkeypatch):
    robot, snapshot, now, calls = adapter_fixture("python_sdk", monkeypatch)

    def accepted_late(message):
        calls.append(message)
        now[0] += 0.015

    robot.command_pub.raw.write = accepted_late
    target = robot.config["DEFAULT_DOF_ANGLES"]
    assert robot.send_before(target, snapshot, 100.01) is True
    assert len(calls) == robot.total_sent == 1
    np.testing.assert_allclose(robot.last_accepted_target, target)
    assert robot.command_pub.last_write["accepted"] is True
    assert robot.command_pub.last_write["completed_after_deadline"] is True
    assert robot.revoked and not robot.control_confirmed


@pytest.mark.parametrize("backend", ["python_sdk", "cpp_sdk"])
@pytest.mark.parametrize(
    "deadline", [None, float("nan"), float("inf"), 100.0, True, "100.01"]
)
def test_invalid_or_expired_complete_cycle_deadline_revokes_without_write(
    monkeypatch, backend, deadline
):
    robot, snapshot, _, calls = adapter_fixture(backend, monkeypatch)
    assert (
        robot.send_before(robot.config["DEFAULT_DOF_ANGLES"], snapshot, deadline)
        is False
    )
    assert calls == [] and robot.total_sent == 0
    assert robot.revoked and not robot.control_confirmed


def test_legacy_two_argument_deadline_keeps_existing_transport_limit():
    snapshot = SimpleNamespace(received_at=100.0)
    assert sdk._command_deadline(100.0, snapshot, None) == 100.02
    assert sdk._command_deadline(100.0, snapshot, 100.005) == 100.005
    assert sdk._command_deadline(100.0, snapshot, 101.0) == 100.02
    snapshot.received_at = 99.95
    assert sdk._command_deadline(100.0, snapshot, 100.02) == pytest.approx(100.01)


@pytest.mark.parametrize("conversion_delay", [0.0, 0.005])
def test_engine_converts_remaining_budget_without_shared_clock_epoch(
    monkeypatch, conversion_delay
):
    now = [100.0]
    config = load_config()
    robot = MemoryRobot(config, clock=lambda: now[0])
    engine = Engine(config, robot, original_ik=False, clock=lambda: now[0])
    calls = []

    def send_before(target, snapshot, deadline):
        calls.append(deadline)
        return robot.send(target, snapshot)

    robot.send_before = send_before
    # Distinct epochs prove no direct use of perf_counter as a monotonic stamp.
    perf = [10.0]

    def monotonic():
        perf[0] += conversion_delay
        return 100.0

    monkeypatch.setattr(
        engine_module,
        "time",
        SimpleNamespace(perf_counter=lambda: perf[0], monotonic=monotonic),
    )
    try:
        robot.update()
        engine.authorize_offline()
        assert engine.cycle(started_at=9.993) is not None
        assert calls == [pytest.approx(100.013 - conversion_delay)]
        assert robot.total_sent == engine.history_commits == 1
    finally:
        engine.close()


def test_real_transport_requires_explicit_deadline_capability(monkeypatch):
    from sim2real import admission

    monkeypatch.setattr(admission, "require_permit", lambda *args, **kwargs: True)
    with pytest.raises(PermissionError, match="complete-cycle send deadline"):
        Engine({}, SimpleNamespace(mode="real"), permit=object())
