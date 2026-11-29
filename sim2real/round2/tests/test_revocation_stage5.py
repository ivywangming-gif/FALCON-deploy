"""Independent stage-5 shared cancellation review, actual IK/ONNX, no network.

Lifecycle entry is injected to isolate each cancellation boundary. The separate
whole_loop reproduction exercises the original keyboard and 10s initialization.
"""

from __future__ import annotations

import copy
import multiprocessing as mp

import numpy as np
import pytest

from sim2real.minimal.config import load_config
from sim2real.minimal.engine import Engine, MemoryRobot


class Clock:
    def __init__(self):
        self.now = 1.0

    def __call__(self):
        return self.now


def same(actual, expected):
    if isinstance(expected, dict):
        assert actual.keys() == expected.keys()
        for key, value in expected.items():
            same(actual[key], value)
    elif isinstance(expected, (list, tuple)):
        assert len(actual) == len(expected)
        for i, value in enumerate(expected):
            same(actual[i], value)
    elif isinstance(expected, np.ndarray):
        np.testing.assert_array_equal(actual, expected)
    else:
        assert actual == expected


@pytest.fixture
def rig():
    flag = mp.get_context("spawn").Value("b", 0, lock=False)
    clock = Clock()
    config = load_config()
    robot = MemoryRobot(config, clock)
    engine = Engine(config, robot, clock=clock, original_ik=True, cancelled=lambda: bool(flag.value))
    robot.update()
    engine.authorize_offline()
    engine.phase = "ACTIVE"
    engine.last_target = robot.q.copy()
    yield engine, robot, clock, flag
    engine.close()


def cycle(rig):
    engine, robot, clock, _flag = rig
    clock.now += 0.02
    robot.update()
    return engine.cycle()


def assert_no_resume(rig, expected_sent):
    engine, robot, _clock, flag = rig
    assert engine.phase in ("FAULT", "SHUTDOWN")
    flag.value = 0  # a cleared advisory flag never re-authorizes a revoked run
    before = copy.deepcopy(engine.core.transaction_state())
    for _ in range(3):
        assert cycle(rig) is None
    assert robot.total_sent == expected_sent
    same(engine.core.transaction_state(), before)


def test_cancelled_at_cycle_entry_never_calls_native_candidate(rig):
    engine, robot, _clock, flag = rig
    before = copy.deepcopy(engine.core.transaction_state())
    calls = []
    original = engine.core.candidate

    def candidate(*args, **kwargs):
        calls.append(True)
        return original(*args, **kwargs)

    engine.core.candidate = candidate
    flag.value = 1
    assert cycle(rig) is None
    assert not calls and robot.total_sent == 0
    assert engine.history_commits == 0
    same(engine.core.transaction_state(), before)
    assert_no_resume(rig, 0)


@pytest.mark.parametrize("phase", ["ACTIVE", "INITIALIZING"])
def test_shared_cancel_after_actual_ik_onnx_rolls_back_all_state(rig, phase):
    engine, robot, _clock, flag = rig
    engine.phase = phase
    engine.init_start = robot.q.copy()
    engine.init_count = 250
    before = copy.deepcopy(engine.core.transaction_state())
    original = engine.core.candidate

    def candidate(*args, **kwargs):
        result = original(*args, **kwargs)
        flag.value = 1
        return result

    engine.core.candidate = candidate
    assert cycle(rig) is None
    assert robot.total_sent == 0 and engine.history_commits == 0
    assert engine.init_count == 250
    same(engine.core.transaction_state(), before)
    assert_no_resume(rig, 0)


@pytest.mark.parametrize("boundary", ["physical", "integrity"])
def test_cancellation_in_last_send_gate_still_blocks_transport(rig, boundary):
    engine, robot, _clock, flag = rig
    before = copy.deepcopy(engine.core.transaction_state())
    name = "physical_check" if boundary == "physical" else "integrity_check"
    original = getattr(engine, name)
    calls = []

    def final_check(*args, **kwargs):
        value = original(*args, **kwargs)
        calls.append(True)
        if len(calls) == 2:
            flag.value = 1
        return value

    setattr(engine, name, final_check)
    assert cycle(rig) is None
    assert len(calls) >= 2 and flag.value
    assert robot.total_sent == 0 and engine.history_commits == 0
    same(engine.core.transaction_state(), before)
    assert_no_resume(rig, 0)


def test_cancellation_inside_successful_write_keeps_acceptance_ledger(rig):
    engine, robot, _clock, flag = rig
    before = copy.deepcopy(engine.core.transaction_state())
    previous_target = engine.last_target.copy()
    original = robot.send

    def in_flight_write(*args, **kwargs):
        flag.value = 1  # final gate already passed; models a write now in flight
        return original(*args, **kwargs)

    robot.send = in_flight_write
    assert cycle(rig) is None
    assert robot.total_sent == 1  # an accepted local write cannot be recalled
    assert engine.history_commits == 0
    np.testing.assert_array_equal(engine.last_target, previous_target)
    same(engine.core.transaction_state(), before)
    assert any(item["kind"] == "accepted_after_revoke" for item in engine.ring)
    assert_no_resume(rig, 1)


def test_cancellation_inside_rejected_write_cannot_commit(rig):
    engine, robot, _clock, flag = rig
    before = copy.deepcopy(engine.core.transaction_state())

    def rejected(*_args, **_kwargs):
        flag.value = 1
        return False

    robot.send = rejected
    assert cycle(rig) is None
    assert robot.total_sent == 0 and engine.history_commits == 0
    same(engine.core.transaction_state(), before)
    assert_no_resume(rig, 0)


def test_cancellation_predicate_error_fails_closed_before_candidate(rig):
    engine, robot, _clock, _flag = rig
    before = copy.deepcopy(engine.core.transaction_state())

    def unavailable():
        raise RuntimeError("injected cancellation channel failure")

    engine.cancelled = unavailable
    assert cycle(rig) is None
    assert robot.total_sent == 0 and engine.history_commits == 0
    same(engine.core.transaction_state(), before)
    assert_no_resume(rig, 0)
