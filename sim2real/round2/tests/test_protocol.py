"""Actual SDK HG wire tests; native DDS tests run in fresh loopback-only children.

These tests deliberately never import minimal.engine or initialize a physical NIC.
"""

import copy
import json
import os
from pathlib import Path
import struct
import subprocess
import sys
import uuid

import numpy as np
import pytest

SIM2REAL = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(SIM2REAL))

from minimal.config import load_config  # noqa: E402
from minimal import protocol  # noqa: E402
from minimal.state import StateReceiver  # noqa: E402
from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowState_  # noqa: E402
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_  # noqa: E402
from unitree_sdk2py.utils.crc import CRC  # noqa: E402


@pytest.fixture(scope="module")
def config():
    return load_config()


def command(config):
    return protocol.build_hg(config, config["DEFAULT_DOF_ANGLES"], 5)


def independent_command_native_bytes(msg):
    """HG native ABI layout: header4 + 35 motor28 + reserve16 + CRC4."""
    data = bytearray(struct.pack("<BB2x", msg.mode_pr, msg.mode_machine))
    for motor in msg.motor_cmd:
        data.extend(
            struct.pack(
                "<B3x5fI",
                motor.mode,
                motor.q,
                motor.dq,
                motor.tau,
                motor.kp,
                motor.kd,
                motor.reserve,
            )
        )
    data.extend(struct.pack("<5I", *msg.reserve, msg.crc))
    return bytes(data)


def independent_crc(native_bytes):
    """Direct polynomial division over native little-endian uint32 words."""
    assert len(native_bytes) % 4 == 0
    crc = 0xFFFFFFFF
    for (word,) in struct.iter_unpack("<I", native_bytes[:-4]):
        crc ^= word
        for _ in range(32):
            crc = ((crc << 1) ^ (0x04C11DB7 if crc & 0x80000000 else 0)) & 0xFFFFFFFF
    return crc


def test_actual_sdk_types_headers_slots_and_independent_crc(config):
    msg = command(config)
    assert type(msg) is LowCmd_
    assert msg.__idl_typename__ == "unitree_hg.msg.dds_.LowCmd_"
    assert msg.mode_pr == 0 and msg.mode_machine == 5
    assert len(msg.motor_cmd) == 35 and len(msg.reserve) == 4
    assert not hasattr(msg, "level_flag") and not hasattr(msg, "gpio")
    assert [m.mode for m in msg.motor_cmd] == [1] * 29 + [0] * 6
    assert msg.reserve == [0] * 4
    for m in msg.motor_cmd[29:]:
        assert [m.q, m.dq, m.tau, m.kp, m.kd, m.reserve] == [0] * 6
    packed = independent_command_native_bytes(msg)
    assert len(packed) == 1004
    assert msg.crc == independent_crc(packed) == CRC().Crc(msg)
    altered = bytearray(packed)
    altered[8] ^= 1
    assert independent_crc(bytes(altered)) != msg.crc


def test_actual_cdr_command_and_state_roundtrip(config):
    msg = command(config)
    wire = msg.serialize()
    assert len(wire) == 1004
    decoded = LowCmd_.deserialize(wire)
    assert decoded == msg
    assert CRC().Crc(decoded) == decoded.crc
    state = unitree_hg_msg_dds__LowState_()
    state.mode_machine = 5
    state.tick = 4294967294
    state.imu_state.quaternion[:] = [1.0, 0.0, 0.0, 0.0]
    state.crc = CRC().Crc(state)
    swire = state.serialize()
    assert len(swire) == 2092
    decoded_state = LowState_.deserialize(swire)
    # Cyclone maps IDL uint8 arrays to bytes on decode; the SDK default is list.
    assert list(decoded_state.wireless_remote) == list(state.wireless_remote)
    state.wireless_remote = decoded_state.wireless_remote
    assert decoded_state == state
    assert decoded_state.serialize() == swire
    assert CRC().Crc(decoded_state) == decoded_state.crc


def test_builder_has_no_shared_command_or_motor_aliases(config):
    first, second = command(config), command(config)
    assert first is not second
    assert len({id(m) for m in first.motor_cmd}) == 35
    assert all(first.motor_cmd[i] is not second.motor_cmd[i] for i in range(35))
    first.motor_cmd[0].q += 0.01
    assert first.motor_cmd[0].q != second.motor_cmd[0].q
    assert protocol.validate_hg(config, second, 5)


def test_all_29_unique_values_nonidentity_mapping_and_receive_inverse(config):
    # Generic mapping test does not claim the trained G1 mapping is nonidentity.
    c = copy.deepcopy(config)
    permutation = np.random.default_rng(20261125).permutation(29).tolist()
    c["JOINT2MOTOR"] = permutation
    c["MOTOR2JOINT"] = np.argsort(permutation).tolist()
    c["motor_pos_lower_limit_list"] = [-10.0] * 29
    c["motor_pos_upper_limit_list"] = [10.0] * 29
    c["motor_vel_limit_list"] = [10.0] * 29
    c["motor_effort_limit_list"] = [10.0] * 29
    q = np.linspace(-0.14, 0.14, 29)
    dq = np.linspace(0.2, 0.48, 29)
    tau = np.linspace(0.5, 0.78, 29)
    msg = protocol.build_hg(c, q, 5, dq=dq, tau=tau)
    msg = LowCmd_.deserialize(msg.serialize())
    assert len({m.q for m in msg.motor_cmd[:29]}) == 29
    state = unitree_hg_msg_dds__LowState_()
    state.imu_state.quaternion[:] = [1.0, 0.0, 0.0, 0.0]
    state.mode_machine = 5
    state.tick = 123
    for joint, motor in enumerate(permutation):
        m = msg.motor_cmd[motor]
        assert (m.q, m.dq, m.tau) == tuple(
            float(np.float32(a[joint])) for a in (q, dq, tau)
        )
        state.motor_state[motor].q = m.q
        state.motor_state[motor].dq = m.dq
        state.motor_state[motor].tau_est = m.tau
    state.crc = CRC().Crc(state)
    receiver = StateReceiver(c, clock=lambda: 1.0)
    snapshot = receiver.ingest_hg(LowState_.deserialize(state.serialize()), CRC())
    assert snapshot.valid and snapshot.tick == 123 and snapshot.mode_machine == 5
    np.testing.assert_array_equal(snapshot.data[0, 7:36], q.astype(np.float32))
    np.testing.assert_array_equal(snapshot.data[0, 42:71], dq.astype(np.float32))
    np.testing.assert_array_equal(snapshot.data[0, 77:106], tau.astype(np.float32))
    receiver.close()


@pytest.mark.parametrize("name", ["q", "dq", "tau"])
@pytest.mark.parametrize(
    "bad",
    [
        np.zeros(28),
        np.zeros((1, 29)),
        [float("nan")] * 29,
        [float("inf")] * 29,
        [1e100] * 29,
    ],
)
def test_builder_rejects_shape_nonfinite_unrepresentable(config, name, bad):
    args = {"q": config["DEFAULT_DOF_ANGLES"], "dq": np.zeros(29), "tau": np.zeros(29)}
    args[name] = bad
    with np.errstate(over="ignore"), pytest.raises(ValueError):
        protocol.build_hg(config, args.pop("q"), 5, **args)


@pytest.mark.parametrize("mode", [-1, 256, True, 5.0, None])
def test_builder_rejects_non_byte_machine_mode(config, mode):
    with pytest.raises(ValueError):
        protocol.build_hg(config, config["DEFAULT_DOF_ANGLES"], mode)


@pytest.mark.parametrize(
    "field,value",
    [
        ("q", float("nan")),
        ("dq", float("inf")),
        ("tau", 1e100),
        ("kp", -1),
        ("kd", -1),
        ("kp", 0),
        ("kd", 0),
        ("reserve", 1),
        ("mode", 0),
        ("q", 100),
        ("dq", 10000),
        ("tau", 10000),
    ],
)
def test_validation_rejects_invalid_active_motor_fields(config, field, value):
    msg = command(config)
    setattr(msg.motor_cmd[0], field, value)
    with pytest.raises(ValueError):
        protocol.validate_hg(config, msg, 5)


@pytest.mark.parametrize(
    "field,value",
    [
        ("q", 0.01),
        ("dq", 0.01),
        ("tau", 0.01),
        ("kp", 0.01),
        ("kd", 0.01),
        ("mode", 1),
        ("reserve", 1),
    ],
)
def test_validation_rejects_spare_slot_activity(config, field, value):
    msg = command(config)
    setattr(msg.motor_cmd[34], field, value)
    with pytest.raises(ValueError):
        protocol.validate_hg(config, msg, 5)


@pytest.mark.parametrize("fault", ["mode_pr", "mode_machine", "slot_count", "reserve"])
def test_validation_rejects_header_slot_and_reserved_faults(config, fault):
    msg = command(config)
    if fault == "slot_count":
        msg.motor_cmd.pop()
    elif fault == "reserve":
        msg.reserve[3] = 1
    else:
        setattr(msg, fault, 2)
    with pytest.raises(ValueError):
        protocol.validate_hg(config, msg, 5)


def test_actual_crc_corruption_replaces_latest_feedback_with_invalid(config):
    receiver = StateReceiver(config, clock=lambda: 1.0)
    state = unitree_hg_msg_dds__LowState_()
    state.imu_state.quaternion[:] = [1.0, 0.0, 0.0, 0.0]
    state.mode_machine = 5
    state.crc = CRC().Crc(state)
    assert receiver.ingest_hg(state, CRC()).valid
    state.motor_state[3].q = 0.5
    rejected = receiver.ingest_hg(state, CRC())
    assert not rejected.valid and "CRC mismatch" in rejected.reason
    assert receiver.snapshot() is rejected
    receiver.close()


def test_loopback_guard_rejects_reused_factory_before_initialization(monkeypatch):
    from unitree_sdk2py.core.channel import ChannelFactory

    monkeypatch.setattr(ChannelFactory, "_ChannelFactory__initialized", True)
    with pytest.raises(RuntimeError, match="fresh isolated process"):
        protocol.initialize_loopback()


def test_loopback_guard_rejects_missing_loopback_before_initialization(monkeypatch):
    from unitree_sdk2py.core.channel import ChannelFactory

    monkeypatch.setattr(ChannelFactory, "_ChannelFactory__initialized", False)
    monkeypatch.setattr(
        protocol.socket, "if_nameindex", lambda: [(2, "falcon_not_a_nic")]
    )
    with pytest.raises(RuntimeError, match="loopback interface unavailable"):
        protocol.initialize_loopback()


def run_native_child(source, timeout=20):
    environment = os.environ.copy()
    environment["PYTHONPATH"] = str(SIM2REAL)
    result = subprocess.run(
        [sys.executable, "-c", source],
        cwd=SIM2REAL,
        env=environment,
        capture_output=True,
        text=True,
        timeout=timeout,
    )
    assert result.returncode == 0, result.stdout + result.stderr
    return result


def test_single_instance_actual_cross_process_lock_and_reacquire():
    name = "falcon-round2-test-" + uuid.uuid4().hex
    lock = protocol.SingleInstance(name)
    try:
        run_native_child(
            "from minimal.protocol import SingleInstance\n"
            "try:\n"
            f"    SingleInstance({name!r})\n"
            "except RuntimeError:\n"
            "    print('LOCK_REJECTED')\n"
            "else:\n"
            "    raise AssertionError('second process acquired active lock')\n"
        )
    finally:
        lock.close()
        lock.close()
    run_native_child(
        f"from minimal.protocol import SingleInstance\nx=SingleInstance({name!r})\nx.close()\n"
    )


def test_original_sdk_native_invalid_interface_fails_without_participant():
    result = run_native_child("""
from unitree_sdk2py.core.channel import ChannelFactory
import socket
name = 'falcon_round2_missing_loopback'
assert name not in dict(socket.if_nameindex()).values()
factory = ChannelFactory()
assert factory.Init(177, name) is False
assert getattr(ChannelFactory, '_ChannelFactory__participant', None) is None
assert not getattr(ChannelFactory, '_ChannelFactory__initialized', False)
print('NATIVE_INVALID_INTERFACE_REJECTED_NO_PARTICIPANT')
""")
    assert "NATIVE_INVALID_INTERFACE_REJECTED_NO_PARTICIPANT" in result.stdout


def test_actual_sdk_loopback_dds_roundtrip_29_unique_fields():
    result = run_native_child(
        """
import json, threading, time
import numpy as np
from minimal.config import load_config
from minimal.protocol import initialize_loopback, build_hg, validate_hg, SIM_DOMAIN, SIM_COMMAND_TOPIC
from unitree_sdk2py.core.channel import ChannelPublisher, ChannelSubscriber
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_
from unitree_sdk2py.utils.crc import CRC
interface=initialize_loopback()
assert interface in ('lo0','lo') and SIM_DOMAIN == 177
assert SIM_COMMAND_TOPIC == 'rt/falcon_round2/lowcmd'
c=load_config()
q=np.asarray(c['DEFAULT_DOF_ANGLES']) + np.arange(29)*0.0001
dq=np.arange(29)*0.001
tau=np.arange(29)*0.002
msg=build_hg(c,q,5,dq=dq,tau=tau)
received=[]
event=threading.Event()
def callback(value):
    received.append(value)
    event.set()
sub=ChannelSubscriber(SIM_COMMAND_TOPIC,LowCmd_)
pub=ChannelPublisher(SIM_COMMAND_TOPIC,LowCmd_)
try:
    sub.Init(callback,1)
    pub.Init()
    deadline=time.monotonic()+3.0
    writes=0
    while not event.is_set() and time.monotonic()<deadline:
        assert pub.Write(msg,0.05) is True
        writes+=1
        event.wait(0.02)
    assert received, 'no native DDS callback'
    actual=received[-1]
    assert validate_hg(c,actual,5)
    assert CRC().Crc(actual)==actual.crc
    assert len({m.q for m in actual.motor_cmd[:29]})==29
    for i,m in enumerate(actual.motor_cmd[:29]):
        assert (m.q,m.dq,m.tau)==tuple(float(np.float32(a[i])) for a in (q,dq,tau))
    print(json.dumps({'status':'PASS','scope':'actual SDK native loopback lowcmd pub/sub; no engine',
        'domain':SIM_DOMAIN,'interface':interface,'topic':SIM_COMMAND_TOPIC,
        'writes':writes,'received':len(received),'active_unique_joints':29,'slots':len(actual.motor_cmd)}))
finally:
    pub.Close()
    sub.Close()
""",
        timeout=20,
    )
    rows = [
        json.loads(line)
        for line in result.stdout.splitlines()
        if line.startswith('{"status"')
    ]
    assert len(rows) == 1 and rows[0]["status"] == "PASS"
    evidence = SIM2REAL / "round2/evidence/protocol-native-dds.json"
    evidence.parent.mkdir(parents=True, exist_ok=True)
    evidence.write_text(json.dumps(rows[0], indent=2) + "\n")
