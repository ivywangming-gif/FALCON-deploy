"""Production lifecycle tests. These are explicitly Python fakes, not Native evidence."""

from __future__ import annotations

import gc
import json
import subprocess
import sys
import time

import numpy as np
import pytest

from sim2real import deployment
from sim2real.commands import Command, CommandChannel, apply_command
from sim2real.minimal.config import ConfigError, load_config, validate
from sim2real.minimal.engine import Engine, MemoryRobot


class FixtureTransport(MemoryRobot):
    mode = "loopback-dds"
    remote = None

    def __init__(self, config, *, fault=None):
        super().__init__(config)
        self.fault = fault
        self.polls = 0
        self.revoked = False
        self.reason = ""
        self.control_confirmed = False
        self.close_calls = 0

    def poll(self):
        self.polls += 1
        if self.fault == "missing":
            return
        if self.fault == "stale" and self.polls > 1:
            return
        frame = self.update()
        if self.fault == "invalid" and self.polls >= 3:
            self.receiver.ingest(np.full((1, 141), np.nan), tick=self.tick)
        return frame

    def wait_ready(self, timeout=2):
        return self.fault != "unmatched"

    def enable_control(self):
        self.control_confirmed = True
        return True

    def revoke(self, reason):
        self.revoked = True
        self.control_confirmed = False
        self.reason = reason

    def send(self, target, snapshot):
        if self.fault == "send":
            return False
        if self.fault == "late":
            time.sleep(0.025)
        result = super().send(target, snapshot)
        if self.fault == "receipt":
            self.last_accepted_target = np.zeros(28)
        if self.fault == "revoke_after_send":
            self.revoke("native permission revoked during Write")
        return result

    def close(self):
        self.close_calls += 1
        super().close()


@pytest.fixture
def config():
    return load_config()


@pytest.mark.parametrize(
    "field,value",
    [("MODE_MACHINE", value) for value in (-1, 256, True, 5.0, "5", None)]
    + [("MODE_PR", value) for value in (1, False, 0.0, "0", None)],
)
def test_invalid_hg_mode_configuration_is_rejected(config, field, value):
    config["UNITREE_LEGGED_CONST"][field] = value
    with pytest.raises(ConfigError, match=field):
        validate(config)


@pytest.mark.parametrize("observed_mode", [5, 6])
def test_engine_requires_configured_machine_mode(config, observed_mode):
    # A non-default, explicitly configured mode must work; receiving the old
    # default must not silently override it. This never initializes SDK/DDS.
    config["UNITREE_LEGGED_CONST"]["MODE_MACHINE"] = 6
    config = validate(config)
    robot = MemoryRobot(config)
    engine = Engine(config, robot, original_ik=False)
    try:
        frame = robot.update()
        robot.receiver.ingest(frame.data, tick=robot.tick, mode_machine=observed_mode)
        engine.authorize_offline()
        result = engine.cycle(budget=False)
        if observed_mode == 6:
            assert result is not None and engine.phase == "HOLD"
            assert robot.total_sent == engine.history_commits == 1
        else:
            assert result is None and engine.phase == "FAULT"
            assert "unexpected mode_machine" in engine.reason
            assert robot.total_sent == engine.history_commits == 0
    finally:
        engine.close()


@pytest.fixture(autouse=True)
def isolate_native_ik_allocations(request, monkeypatch):
    # One lifecycle case explicitly exercises original IK. Fault-path unit cases
    # keep actual ONNX/Engine but do not repeatedly allocate CasADi solver graphs
    # in one pytest process; the full Native chain separately covers original IK.
    gc.collect()
    if request.node.name != "test_formal_core_uses_real_model_and_ik_and_cleans_up":
        original = deployment.Engine

        def fixed_reference_engine(*args, **kwargs):
            kwargs["original_ik"] = False
            return original(*args, **kwargs)

        monkeypatch.setattr(deployment, "Engine", fixed_reference_engine)
    yield
    gc.collect()


def options(tmp_path, **overrides):
    value = dict(
        mode="sdk-test",
        backend="cpp_sdk",
        seconds=0.12,
        output_dir=str(tmp_path),
        label="test",
    )
    value.update(overrides)
    return value


def session(tmp_path, config, fault=None, **overrides):
    made = []

    def factory(c, backend, **kwargs):
        assert backend == overrides.get("backend", "cpp_sdk")
        assert kwargs == dict(mode="loopback-dds", communication=None, permit=None)
        robot = FixtureTransport(c, fault=fault)
        made.append(robot)
        return robot

    result = deployment.run_session(
        options(tmp_path, **overrides), transport_factory=factory
    )
    return result, made[0]


@pytest.mark.parametrize("mode", ["real", "real-readonly"])
def test_unsigned_real_rejected_before_factory(tmp_path, mode):
    calls = []
    with pytest.raises(PermissionError, match="no signed laboratory review"):
        deployment.run_session(
            dict(mode=mode, output_dir=str(tmp_path)),
            transport_factory=lambda *a, **kw: calls.append(a),
        )
    assert calls == []
    assert list(tmp_path.iterdir()) == []


def test_formal_core_uses_real_model_and_ik_and_cleans_up(tmp_path, config):
    result, robot = session(tmp_path, config)
    assert result["status"] == "PASS"
    assert result["production_entry"] is True
    assert result["isolated"] is True
    assert result["real_robot_authorized"] is False
    assert result["sent"] == result["history_commits"] > 0
    assert result["phases"] == {"HOLD": result["cycles"]}
    assert robot.closed and robot.revoked and robot.close_calls == 1
    trace = [json.loads(x) for x in (tmp_path / "test.jsonl").read_text().splitlines()]
    cycle = next(x for x in trace if x["kind"] == "cycle")
    assert np.array(cycle["input"]).shape == (1, 575)
    assert np.array(cycle["raw_action"]).shape == (1, 29)
    assert "ik_s" in cycle["timing"]
    from sim2real.minimal.runner import replay

    replayed = replay(tmp_path / "test.jsonl", config)
    assert replayed["status"] == "PASS"
    assert replayed["commands_compared"] == result["sent"]


@pytest.mark.parametrize("backend", ["python_sdk", "cpp_sdk"])
def test_explicit_backend_without_fallback(tmp_path, config, backend):
    result, _ = session(tmp_path, config, backend=backend)
    assert result["backend"] == backend


@pytest.mark.parametrize(
    "fault,reason",
    [
        ("send", "SDK send rejected"),
        ("receipt", "invalid accepted-target receipt"),
        ("late", "SDK completed after 20ms"),
        ("invalid", "invalid state"),
        ("stale", "stale or future state"),
        ("revoke_after_send", "authority revoked during accepted"),
    ],
)
def test_faults_latch_and_never_commit_failed_candidate(
    tmp_path, config, fault, reason
):
    result, robot = session(tmp_path, config, fault=fault, seconds=0.2)
    assert result["status"] == "FAIL"
    assert reason in result["reason"]
    assert result["phases"]["FAULT"] == 1
    assert robot.closed and robot.revoked
    if fault in ("send", "receipt", "late", "revoke_after_send"):
        assert result["history_commits"] == 0
        assert result["sent"] == (0 if fault == "send" else 1)
    if fault == "revoke_after_send":
        trace = [
            json.loads(x) for x in (tmp_path / "test.jsonl").read_text().splitlines()
        ]
        assert sum(x["kind"] == "accepted_after_revoke" for x in trace) == 1


def test_missing_first_state_is_bounded_and_closes(tmp_path, config):
    made = []

    def factory(c, *a, **kw):
        made.append(FixtureTransport(c, fault="missing"))
        return made[0]

    start = time.monotonic()
    with pytest.raises(TimeoutError, match="first state timeout"):
        deployment.run_session(options(tmp_path), transport_factory=factory)
    assert time.monotonic() - start < 8
    assert made[0].closed
    assert made[0].total_sent == 0


def test_startup_unmatched_closes_without_sending(tmp_path, config):
    made = []

    def factory(c, *a, **kw):
        made.append(FixtureTransport(c, fault="unmatched"))
        return made[0]

    with pytest.raises(TimeoutError, match="did not match"):
        deployment.run_session(options(tmp_path), transport_factory=factory)
    assert made[0].closed and made[0].total_sent == 0


def test_initialization_failure_propagates_without_fallback(tmp_path):
    count = []

    def factory(*a, **kw):
        count.append(kw)
        raise ImportError("native dependency missing")

    with pytest.raises(ImportError, match="native dependency missing"):
        deployment.run_session(options(tmp_path), transport_factory=factory)
    assert len(count) == 1


def test_external_commands_cannot_send_and_training_bounds_remain(config):
    robot = MemoryRobot(config)
    engine = Engine(config, robot, original_ik=False)
    try:
        robot.update()
        engine.authorize_offline()
        apply_command(engine, Command.create("stand", True))
        apply_command(engine, Command.create("velocity", (0.2, -0.1, 0.3)))
        apply_command(engine, Command.create("height", 0.7))
        apply_command(engine, Command.create("waist", (0.1, 0.0, 0.0)))
        assert robot.total_sent == 0
        np.testing.assert_allclose(engine.core.lin_vel_command[0], [0.2, -0.1])
        assert engine.core.ang_vel_command[0, 0] == 0.3
        for kind, value in [
            ("height", 0.8),
            ("waist", (0, 0.1, 0)),
            ("velocity", (2, 0, 0)),
            ("sdk-write", 1),
            ("hand_delta", (0, 0, float("nan"))),
        ]:
            with pytest.raises(ValueError):
                Command.create(kind, value)
        command = Command.create("policy")
        with pytest.raises(ValueError, match="expired"):
            apply_command(engine, command, now=command.valid_until)
        engine.fault("latched")
        with pytest.raises(PermissionError):
            apply_command(engine, Command.create("initialize"))
        assert robot.total_sent == 0
    finally:
        engine.close()


def test_offline_authorization_cannot_enable_real(config):
    robot = MemoryRobot(config)
    robot.mode = "real"
    with pytest.raises(PermissionError, match="independent laboratory review"):
        Engine(config, robot, original_ik=False)


def test_script_shutdown_uses_same_engine_event_path(tmp_path, config):
    script = tmp_path / "commands.json"
    script.write_text(
        json.dumps(
            [dict(at=0, kind="stand", value=True), dict(at=0.04, kind="shutdown")]
        )
    )
    result, robot = session(tmp_path, config, input_script=str(script), seconds=0.2)
    assert result["status"] == "PASS"
    assert result["phases"]["SHUTDOWN"] == 1
    assert result["inputs_applied"] == 2
    assert robot.revoked and robot.closed


def test_external_channel_latest_value_deadman_and_no_reconnect():
    now = [1.0]
    channel = CommandChannel(clock=lambda: now[0])
    channel.submit(Command.create("velocity", (0.1, 0, 0), clock=lambda: now[0]))
    channel.submit(Command.create("velocity", (0.2, 0, 0), clock=lambda: now[0]))
    assert [c.value for c in channel.drain()] == [(0.2, 0, 0)]
    now[0] += 0.061
    with pytest.raises(PermissionError, match="deadman"):
        channel.drain()
    with pytest.raises(PermissionError):
        channel.submit(Command.create("stand", False, clock=lambda: now[0]))


def test_second_process_lock_rejects_before_sdk_factory(tmp_path):
    holder = subprocess.Popen(
        [
            sys.executable,
            "-c",
            (
                "import sys; from sim2real.minimal.protocol import SingleInstance; "
                "lock=SingleInstance('falcon-round2-engine-dds-177'); "
                "print('LOCKED',flush=True); sys.stdin.read(); lock.close()"
            ),
        ],
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    calls = []
    try:
        assert holder.stdout.readline().strip() == "LOCKED"
        with pytest.raises(RuntimeError, match="another FALCON validation instance"):
            deployment.run_session(
                options(tmp_path), transport_factory=lambda *a, **kw: calls.append(kw)
            )
        assert calls == []
    finally:
        holder.communicate("release", timeout=5)
        if holder.poll() is None:
            holder.kill()
            holder.wait(timeout=5)
    assert holder.returncode == 0

    # The same core can reach its factory once the owning process releases.
    def probe_factory(*a, **kw):
        calls.append(kw)
        raise ImportError("factory reached after lock release")

    with pytest.raises(ImportError, match="factory reached after lock release"):
        deployment.run_session(options(tmp_path), transport_factory=probe_factory)
    assert len(calls) == 1
