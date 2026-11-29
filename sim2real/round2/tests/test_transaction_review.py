"""Independent actual-IK transaction review; C Engine source is not altered."""
import copy
import time

import numpy as np
import pytest

from sim2real.minimal.config import load_config
from sim2real.minimal.engine import Engine, MemoryRobot


class Clock:
    def __init__(self):
        self.now = 1.0
    def __call__(self):
        return self.now


def equal_state(actual, expected):
    if isinstance(expected, dict):
        assert actual.keys() == expected.keys()
        for key in expected:
            equal_state(actual[key], expected[key])
    elif isinstance(expected, (list, tuple)):
        assert len(actual) == len(expected)
        for index, first in enumerate(actual):
            equal_state(first, expected[index])
    elif isinstance(expected, np.ndarray):
        np.testing.assert_array_equal(actual, expected)
    else:
        assert actual == expected


@pytest.fixture
def active():
    config = load_config()
    clock = Clock()
    robot = MemoryRobot(config, clock=clock)
    engine = Engine(config, robot, clock=clock, original_ik=True)
    robot.update()
    engine.authorize_offline()
    # State injection isolates post-inference transaction behavior; initialization
    # sequence and authority itself are separately tested, not bypassed in CLI.
    engine.phase = "ACTIVE"
    engine.last_target = robot.q.copy()
    yield engine, robot, clock
    engine.close()


@pytest.mark.parametrize("failure", ["send_reject", "late_candidate", "invalidated_feedback", "control_revoked", "solver_failure_after_mutation"])
def test_actual_ik_all_numerical_state_restored_on_reject(active, failure):
    engine, robot, clock = active
    before = copy.deepcopy(engine.core.transaction_state())
    original = engine.core.candidate
    def candidate(*args, **kwargs):
        result = original(*args, **kwargs)
        if failure == "late_candidate":
            time.sleep(0.025)
        if failure == "invalidated_feedback":
            robot.receiver.ingest(np.full((1, 141), np.nan))
        if failure == "control_revoked":
            robot.control_confirmed = False
        if failure == "solver_failure_after_mutation":
            raise RuntimeError("injected failure after actual IK/ONNX mutation")
        return result
    engine.core.candidate = candidate
    if failure == "send_reject":
        robot.fail_send = True
    clock.now += 0.02
    robot.update()
    assert engine.cycle() is None
    assert engine.phase == "FAULT"
    assert robot.total_sent == 0
    assert engine.history_commits == 0
    equal_state(engine.core.transaction_state(), before)
    robot.fail_send = False
    robot.control_confirmed = True
    for _ in range(4):
        clock.now += 0.02
        robot.update()
        assert engine.cycle() is None
    assert robot.total_sent == 0
    equal_state(engine.core.transaction_state(), before)


def test_late_write_is_recorded_but_policy_state_not_committed(active):
    engine, robot, clock = active
    before = copy.deepcopy(engine.core.transaction_state())
    robot.delay = 0.025
    clock.now += 0.02
    robot.update()
    assert engine.cycle() is None
    assert engine.phase == "FAULT"
    assert robot.total_sent == 1  # already accepted, cannot be recalled
    assert engine.history_commits == 0
    assert any(record["kind"] == "late_accept" for record in engine.ring)
    equal_state(engine.core.transaction_state(), before)
    assert engine.last_target is not None  # previous committed target stays intact


def test_successful_full_actual_ik_cycle_commits_policy_raw_action(active):
    engine, robot, clock = active
    before = copy.deepcopy(engine.core.transaction_state())
    clock.now += 0.02
    robot.update()
    result = engine.cycle()
    assert result is not None, engine.reason
    assert robot.total_sent == 1 and engine.history_commits == 1
    assert not np.array_equal(engine.core.obs_buf_dict["actor_obs"], before["obs"]["actor_obs"])
    np.testing.assert_array_equal(engine.core.last_policy_action, np.clip(engine.core.last_raw, -100, 100))
    assert not np.array_equal(engine.core.last_policy_action[0], engine.last_target)


def test_initialization_failure_keeps_progress_uncommitted(active):
    engine, robot, clock = active
    engine.phase = "INITIALIZING"
    engine.init_start = robot.q.copy()
    engine.init_count = 250
    before = copy.deepcopy(engine.core.transaction_state())
    robot.fail_send = True
    clock.now += 0.02
    robot.update()
    assert engine.cycle() is None
    assert engine.phase == "FAULT" and engine.init_count == 250
    assert robot.total_sent == 0 and engine.history_commits == 0
    equal_state(engine.core.transaction_state(), before)
