"""Independent final-gate race regressions; synthetic boundary, no DDS or robot.

Protocol decoders use the real pinned Python HG messages/CRC. Native-frame
fixtures test preservation of the C++ receive metadata, not native execution.
"""

import copy
from types import SimpleNamespace

import numpy as np
import pytest

from sim2real.minimal import sdk_backend as sdk
from sim2real.minimal.config import load_config
from sim2real.minimal.state import StateReceiver


def native_frame():
    return dict(
        sequence=1,
        received_at=100.0,
        tick=20,
        mode_machine=5,
        mode_pr=0,
        valid=True,
        crc_ok=True,
        reason="",
        q=(np.arange(35) * 0.01).tolist(),
        dq=(np.arange(35) * 0.02).tolist(),
        tau_est=(np.arange(35) * 0.03).tolist(),
        quaternion=[1, 0, 0, 0],
        gyroscope=[0.1, 0.2, 0.3],
        accelerometer=[1, 2, 3],
        motor_status=[0] * 35,
        temperature=[[20, 25]] * 35,
    )


def test_atomic_native_frame_preserves_receive_time_and_all_distinct_mapping():
    config = load_config()
    config["JOINT2MOTOR"] = list(reversed(range(29)))
    receiver = StateReceiver(config, clock=lambda: 1000.0)
    frame = native_frame()
    snapshot = receiver.ingest_native(frame)
    assert snapshot.valid and snapshot.received_at == 100.0 and snapshot.tick == 20
    np.testing.assert_array_equal(
        snapshot.data[0, 7:36], np.array(frame["q"])[config["JOINT2MOTOR"]]
    )
    frame["q"][0] = 999
    assert receiver.ingest_native(frame) is snapshot
    assert snapshot.received_at == 100.0  # Polling cannot refresh old feedback.
    assert snapshot.temperatures == (25,) * 29


@pytest.mark.parametrize("fault", ["crc", "mode_pr", "imu", "slots", "health"])
def test_native_invalid_frame_replaces_previous_valid_without_becoming_fresh(fault):
    receiver = StateReceiver(load_config())
    frame = native_frame()
    assert receiver.ingest_native(frame).valid
    bad = copy.deepcopy(frame)
    bad.update(sequence=2, received_at=100.02, tick=40)
    if fault == "crc":
        bad.update(valid=False, crc_ok=False, reason="HG CRC mismatch")
    elif fault == "mode_pr":
        bad["mode_pr"] = 1
    elif fault == "imu":
        bad["quaternion"][0] = np.nan
    elif fault == "slots":
        bad["q"].pop()
    else:
        bad["motor_status"][20] = 1
    result = receiver.ingest_native(bad)
    assert not result.valid and result.sequence == 2
    assert not receiver.snapshot().valid


def transport_with_boundary(boundary):
    config = load_config()
    robot = object.__new__(sdk.PythonSdkTransport)
    robot.config, robot.closed, robot.revoked = config, False, False
    robot.control_confirmed = True
    robot.permit = robot._control_client = None
    robot.total_sent, robot.reason = 0, ""
    robot.last_accepted_target = None
    robot.receiver = StateReceiver(config)
    data = np.zeros((1, 141))
    data[0, 3] = 1
    data[0, 7:36] = config["DEFAULT_DOF_ANGLES"]
    original = robot.receiver.ingest(data, tick=20)
    writer = object.__new__(sdk.BoundedPublisher)
    writer.closed = writer.revoked = False
    writer.ready = True
    writer.reason = ""
    calls = []
    writer.raw = SimpleNamespace(write=lambda message: calls.append(message))

    def match():
        if boundary == "authority":
            robot.revoke("test explicit revoke during matching")
        elif boundary == "state":
            robot.receiver.ingest(np.full((1, 141), np.nan), tick=40)
        elif boundary == "closed":
            writer.closed = True
        return 1

    writer.matched = match
    robot.command_pub = writer
    return robot, original, calls


@pytest.mark.parametrize("boundary", ["authority", "state", "closed"])
def test_permission_or_state_change_inside_matching_never_reaches_native_write(
    boundary,
):
    robot, snapshot, calls = transport_with_boundary(boundary)
    assert robot.send(robot.config["DEFAULT_DOF_ANGLES"], snapshot) is False
    assert calls == [] and robot.total_sent == 0
    assert robot.revoked and not robot.control_confirmed
    assert robot.command_pub.last_write["native_called"] is False


@pytest.mark.parametrize("fault", ["mode_pr", "spare_nan"])
def test_python_hg_decoder_checks_protocol_mode_and_all_35_motor_slots(fault):
    from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowState_
    from unitree_sdk2py.utils.crc import CRC

    frame = unitree_hg_msg_dds__LowState_()
    frame.imu_state.quaternion[:] = [1, 0, 0, 0]
    frame.mode_machine = 5
    if fault == "mode_pr":
        frame.mode_pr = 1
    else:
        frame.motor_state[34].q = np.nan
    crc = CRC()
    frame.crc = crc.Crc(frame)
    assert not StateReceiver(load_config()).ingest_hg(frame, crc).valid


def test_pinned_reader_handles_empty_take_and_has_no_delivery_worker():
    """Synthetic pinned layout boundary, followed by actual DDS regressions."""
    owned = SimpleNamespace(_Reader__OnDataAvailable=lambda reader: None)
    calls, errors, initialized, closed = [], [], [], []
    channel = SimpleNamespace(
        _Channel__reader=owned,
        SetReader=lambda **kw: initialized.append(kw),
        CloseReader=lambda: closed.append(True),
    )
    api = SimpleNamespace(
        channel=SimpleNamespace(
            ChannelFactory=lambda: SimpleNamespace(CreateChannel=lambda *a: channel)
        ),
        invalid_sample=type("InvalidSampleFixture", (), {}),
    )
    subscriber = sdk._LatestSubscriber(
        api, "isolated", object, calls.append, errors.append
    )
    assert initialized[0]["queueLen"] == 0
    available = owned._Reader__OnDataAvailable
    available(SimpleNamespace(take=lambda n: []))
    available(SimpleNamespace(take=lambda n: [api.invalid_sample()]))
    assert calls == errors == []
    token = object()
    available(SimpleNamespace(take=lambda n: [token]))
    assert calls == [token]

    def failed_take(n):
        raise OSError("fixture read failure")

    available(SimpleNamespace(take=failed_take))
    assert "fixture read failure" in errors[0]
    subscriber.Close()
    subscriber.Close()
    available(SimpleNamespace(take=lambda n: [object()]))
    assert calls == [token] and closed == [True]


def test_profiler_does_not_count_previous_native_receipt_as_new_write():
    import json

    from scripts.profile_production import Measurements

    robot = SimpleNamespace(
        total_sent=1, last_write={"build_ns": 10, "crc_ns": 20, "write_ns": 30}
    )
    engine = SimpleNamespace(
        robot=robot, phase="HOLD", history_commits=1, reason="", last_timing={}
    )
    measurements = Measurements({"backend": "cpp_sdk"})
    measurements.cycle_wrapper(lambda value: None)(engine)
    row = json.loads(measurements.rows[0])
    assert row["outcome"] == "skipped"
    assert "native_receipt" not in row
    assert "sdk_raw_write_s" not in measurements.values


def test_frame_received_during_snapshot_read_is_checked_against_later_clock(
    monkeypatch,
):
    """Deterministic async-receive boundary; memory transport, actual ONNX."""
    from sim2real.minimal.engine import Engine, MemoryRobot

    now = [1.0]
    config = load_config()
    robot = MemoryRobot(config, clock=lambda: now[0])
    engine = Engine(config, robot, original_ik=False, clock=lambda: now[0])
    try:
        robot.update()
        engine.authorize_offline()
        read = robot.receiver.snapshot
        arrived = []

        def concurrent_read():
            if not arrived:
                now[0] += 0.0001
                arrived.append(robot.update())
            return read()

        monkeypatch.setattr(robot.receiver, "snapshot", concurrent_read)
        record = engine.cycle(budget=False)
        assert arrived[0].received_at > 1.0
        assert record is not None and engine.phase == "HOLD"
        assert robot.total_sent == engine.history_commits == 1
    finally:
        engine.close()
