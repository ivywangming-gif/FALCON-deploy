"""Final runner review: full deadline, replay commit evidence and real-mode lock."""

import copy
import json
import time

import pytest

from sim2real.minimal.config import load_config, provenance
from sim2real.minimal.engine import Engine, MemoryRobot
from sim2real.minimal.runner import LogicalClock, replay


def test_expired_full_cycle_does_not_enter_inference():
    config = load_config()
    robot = MemoryRobot(config)
    engine = Engine(config, robot, original_ik=False)
    try:
        robot.update()
        engine.authorize_offline()

        def forbidden(*args, **kwargs):
            pytest.fail("expired full cycle entered inference")

        engine.core.candidate = forbidden
        assert engine.cycle(started_at=time.perf_counter() - 0.03) is None
        assert engine.phase == "FAULT" and "before inference" in engine.reason
        assert robot.total_sent == engine.history_commits == 0
    finally:
        engine.close()


@pytest.fixture
def trace(tmp_path):
    config = load_config()
    clock = LogicalClock()
    robot = MemoryRobot(config, clock)
    engine = Engine(config, robot, clock=clock, original_ik=False)
    rows = [
        dict(
            kind="metadata",
            trace_schema=3,
            **provenance(config),
            options=dict(reference="fixed", init_shape="linear"),
        )
    ]
    try:
        robot.update()
        engine.authorize_offline()
        for delta in [0.02, 0.03, 0.02]:
            clock.now += delta
            robot.update()
            rows.append(
                dict(
                    kind="raw_input",
                    time=clock.now,
                    control_confirmed=True,
                    keyboard=[],
                    remote=None,
                )
            )
            engine.cycle(budget=False, sampling_guard=True)
            # Record both the input and cycle or sampling skip, exactly as runtime does.
            fresh = list(engine.ring)
            rows += copy.deepcopy(fresh[-2:])
        rows.append(
            dict(
                kind="shutdown",
                total_sent=robot.total_sent,
                history_commits=engine.history_commits,
            )
        )
    finally:
        engine.close()
    path = tmp_path / "trace.jsonl"

    def write(new_rows):
        path.write_text("".join(json.dumps(row) + "\n" for row in new_rows))
        return path

    write(rows)
    return config, rows, write


def test_replay_reproduces_sampling_skip_without_extra_commit(trace):
    config, rows, write = trace
    result = replay(write(rows), config)
    assert result["status"] == "PASS" and result["commands_compared"] == 2
    assert result["inputs"] == 3


@pytest.mark.parametrize(
    "mutation", ["pd", "phase", "extra", "truncate", "missing_cycle", "missing_skip"]
)
def test_replay_rejects_tampered_or_incomplete_commit_evidence(trace, mutation):
    config, rows, write = trace
    if mutation == "pd":
        next(row for row in rows if row["kind"] == "cycle")["kp"][0] += 1
    elif mutation == "phase":
        next(row for row in rows if row["kind"] == "cycle")["phase"] = "ACTIVE"
    elif mutation == "extra":
        rows.insert(1, dict(kind="unrecognized_instruction"))
    elif mutation == "truncate":
        rows.pop()
    elif mutation == "missing_cycle":
        rows.remove(next(row for row in rows if row["kind"] == "cycle"))
    elif mutation == "missing_skip":
        rows.remove(next(row for row in rows if row["kind"] == "period_miss"))
    with pytest.raises((ValueError, AssertionError)):
        replay(write(rows), config)


def test_invalid_future_full_cycle_start_is_rejected():
    config = load_config()
    robot = MemoryRobot(config)
    engine = Engine(config, robot, original_ik=False)
    try:
        robot.update()
        engine.authorize_offline()
        assert engine.cycle(started_at=time.perf_counter() + 1) is None
        assert engine.phase == "FAULT" and robot.total_sent == 0
    finally:
        engine.close()


def descendant_sleep():
    import ctypes

    while True:
        ctypes.CDLL(None).sleep(60)


def native_hang_with_descendant(path, *, progress):
    import ctypes
    import multiprocessing as mp
    from pathlib import Path

    child = mp.get_context("spawn").Process(target=descendant_sleep)
    child.start()
    Path(path).write_text(str(child.pid))
    progress.ready()
    while True:
        ctypes.CDLL(None).sleep(60)


def test_whole_loop_native_hang_reaps_owned_descendant_group(tmp_path):
    import psutil
    from sim2real.minimal.supervisor import run_supervised

    path = tmp_path / "descendant.pid"
    result = run_supervised(
        "sim2real.round2.tests.test_runner_release",
        "native_hang_with_descendant",
        args=(str(path),),
        startup_timeout=10,
        stall_timeout=0.15,
        shutdown_grace=0.1,
    )
    assert result["status"] == "STALL_TIMEOUT", result
    assert result["isolated_process_group"] and not result["child_alive"]
    pid = int(path.read_text())
    deadline = time.monotonic() + 1
    while time.monotonic() < deadline:
        if (
            not psutil.pid_exists(pid)
            or psutil.Process(pid).status() == psutil.STATUS_ZOMBIE
        ):
            break
        time.sleep(0.01)
    else:
        pytest.fail(f"owned descendant remained alive: {pid}")


def test_final_physical_gate_delay_cannot_send_after_deadline():
    config = load_config()
    robot = MemoryRobot(config)
    engine = Engine(config, robot, original_ik=False)
    try:
        robot.update()
        engine.authorize_offline()
        original = engine.physical_check
        calls = []

        def delayed(snapshot):
            original(snapshot)
            calls.append(1)
            if len(calls) == 2:
                time.sleep(0.025)

        engine.physical_check = delayed
        assert engine.cycle() is None
        assert (
            engine.phase == "FAULT" and robot.total_sent == engine.history_commits == 0
        )
        assert "final send gate" in engine.reason
        assert engine.last_timing["failure_elapsed_s"] >= 0.025
        assert engine.last_record["timing"]["final_gate_s"] >= 0.025
    finally:
        engine.close()


@pytest.mark.parametrize("kind", ["text", "bool", "complex", "object"])
def test_protocol_command_rejects_nonreal_numeric_payloads(kind):
    import numpy as np
    from sim2real.minimal.protocol import build_hg

    payload = {
        "text": ["0"] * 29,
        "bool": [True] * 29,
        "complex": np.zeros(29, dtype=complex),
        "object": np.array([0] * 29, dtype=object),
    }[kind]
    with pytest.raises(ValueError):
        build_hg(load_config(), payload, 5)


@pytest.mark.parametrize("axes", [["0", "0", "0"], [False, False, False], [0j, 0j, 0j]])
def test_remote_axes_reject_text_bool_and_complex(axes):
    config = load_config()
    robot = MemoryRobot(config)
    engine = Engine(config, robot, original_ik=False)
    try:
        with pytest.raises(ValueError):
            engine.input.remote(0, axes, time.monotonic())
        assert engine.input.last_received is None
        assert not engine.input.armed and robot.total_sent == 0
    finally:
        engine.close()


def test_mujoco_29_distinct_state_target_and_pd_actuator_slots(monkeypatch):
    import numpy as np
    from sim2real.minimal.runner import MujocoRobot

    config = load_config()
    clock = LogicalClock()
    robot = MujocoRobot(config, clock)
    try:
        q = np.asarray(config["DEFAULT_DOF_ANGLES"]) + np.arange(1, 30) * 0.001
        dq = np.arange(1, 30) * 0.01
        target = q + np.arange(1, 30) * 0.002
        assert len(np.unique(q)) == len(np.unique(dq)) == 29
        robot.data.qpos[7:] = q
        robot.data.qvel[6:] = dq
        robot.mujoco.mj_forward(robot.model, robot.data)
        robot.update()
        snapshot = robot.receiver.snapshot()
        np.testing.assert_array_equal(snapshot.data[0, 7:36], q)
        np.testing.assert_array_equal(snapshot.data[0, 42:71], dq)
        assert robot.send(target, snapshot) is True
        np.testing.assert_array_equal(robot.last_accepted_target, target)
        observed = []
        native_step = robot.mujoco.mj_step

        def capture(model, data):
            observed.append(data.ctrl.copy())
            native_step(model, data)

        monkeypatch.setattr(robot.mujoco, "mj_step", capture)
        robot.advance()
        expected = np.clip(
            np.asarray(config["MOTOR_KP"]) * (target - q)
            - np.asarray(config["MOTOR_KD"]) * dq,
            -np.asarray(config["motor_effort_limit_list"]),
            config["motor_effort_limit_list"],
        )
        np.testing.assert_array_equal(observed[0][:6], np.zeros(6))
        np.testing.assert_allclose(observed[0][6:], expected, rtol=0, atol=1e-12)
    finally:
        robot.close()
