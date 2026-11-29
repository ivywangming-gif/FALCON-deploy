"""Actual-geometry checks for the minimal collision implementation change."""

import numpy as np
import pinocchio as pin
import pytest

from sim2real.minimal.config import load_config
from sim2real.minimal.engine import OfflinePolicy


@pytest.fixture(scope="module")
def core():
    return OfflinePolicy(load_config(), original_ik=True)


def exhaustive_collision(solver, q):
    # Frozen implementation's verdict: compute every unchanged pair and OR
    # its result. Do not call the method under test for the reference result.
    pin.computeCollisions(
        solver.reduced_robot.model, solver.data, solver.geom_model,
        solver.geom_data, q, False,
    )
    return any(result.isCollision() for result in solver.geom_data.collisionResults)


def test_native_early_collision_verdict_matches_all_pairs(core):
    solver = core.upper_body_controller
    model = solver.reduced_robot.model
    rng = np.random.default_rng(20261129)
    samples = np.vstack((np.zeros(model.nq), rng.uniform(
        model.lowerPositionLimit, model.upperPositionLimit, (200, model.nq),
    )))
    outcomes = set()
    for q in samples:
        before = q.copy()
        expected = exhaustive_collision(solver, q)
        assert solver.check_self_collision(q) is expected
        np.testing.assert_array_equal(q, before)
        outcomes.add(expected)
    assert outcomes == {False, True}


def test_real_interpolated_ik_keeps_the_same_collision_verdict(core):
    solver = core.upper_body_controller
    for delta in (0.0, 0.01, -0.01, 0.02, -0.02):
        left = pin.SE3(core.waypoints_left[0])
        right = pin.SE3(core.waypoints_right[0])
        left.translation[2] += delta
        right.translation[2] += delta
        q, _ = solver.get_q_tau(left, right, core.EE_efrc_L, core.EE_efrc_R)
        assert solver.check_self_collision(q) is exhaustive_collision(solver, q)


def test_takeover_transient_commits_only_accepted_steps():
    from sim2real.minimal.engine import Engine, MemoryRobot
    from sim2real.minimal.runner import LogicalClock
    cfg = load_config()
    clock = LogicalClock()
    robot = MemoryRobot(cfg, clock)
    engine = Engine(cfg, robot, original_ik=False, clock=clock)
    try:
        robot.update()
        engine.authorize_offline()
        engine.phase = 'READY'
        engine.last_target = robot.q.copy()
        origin = robot.q.copy()
        desired = origin.copy()
        desired[20] = 1.2
        engine.core.candidate = lambda *a, **kw: (desired.copy(), {})
        engine.core.events.append('policy')
        accepted = []
        for i in range(25):
            clock.now += .02
            robot.update()
            row = engine.cycle(budget=False)
            assert row is not None, engine.reason
            accepted.append(robot.last_accepted_target.copy())
        assert abs(accepted[0][20] - origin[20]) < .01
        transition = np.vstack([origin, *accepted[:20]])
        assert np.max(abs(np.diff(transition, axis=0))) <= .2 + 1e-12
        assert not engine.takeover_pending and engine.takeover_steps == 20
        np.testing.assert_array_equal(accepted[-1], desired)
        # Once joined, normal policy response is preserved (no global limiter).
        desired[20] = .7
        clock.now += .02
        robot.update()
        assert engine.cycle(budget=False) is not None
        np.testing.assert_array_equal(robot.last_accepted_target, desired)
    finally:
        engine.close()


def test_rejected_takeover_does_not_advance_transition():
    from sim2real.minimal.engine import Engine, MemoryRobot
    from sim2real.minimal.runner import LogicalClock
    cfg = load_config()
    clock = LogicalClock()
    robot = MemoryRobot(cfg, clock)
    engine = Engine(cfg, robot, original_ik=False, clock=clock)
    try:
        robot.update()
        engine.authorize_offline()
        engine.phase = 'READY'
        engine.last_target = robot.q.copy()
        target = robot.q.copy()
        target[20] = 1.2
        engine.core.candidate = lambda *a, **kw: (target, {})
        robot.fail_send = True
        engine.core.events.append('policy')
        assert engine.cycle(budget=False) is None
        assert engine.phase == 'FAULT' and engine.takeover_pending
        assert engine.takeover_steps == robot.total_sent == engine.history_commits == 0
    finally:
        engine.close()


def test_moving_policy_cannot_leave_takeover_limiting_balance_indefinitely():
    from sim2real.minimal.engine import Engine, MemoryRobot
    from sim2real.minimal.runner import LogicalClock
    cfg = load_config()
    clock = LogicalClock()
    robot = MemoryRobot(cfg, clock)
    engine = Engine(cfg, robot, original_ik=False, clock=clock)
    try:
        robot.update()
        engine.authorize_offline()
        engine.phase = 'READY'
        engine.last_target = robot.q.copy()
        def moving(*args, **kwargs):
            target = robot.q.copy()
            target[20] = 1.5 if engine.takeover_steps % 2 == 0 else -1.5
            return target, {}
        engine.core.candidate = moving
        engine.core.events.append('policy')
        for _ in range(50):
            clock.now += .02
            robot.update()
            assert engine.cycle(budget=False) is not None, engine.reason
        clock.now += .02
        robot.update()
        assert engine.cycle(budget=False) is None
        assert engine.phase == 'FAULT' and 'did not converge' in engine.reason
        assert robot.total_sent == engine.takeover_steps == 50
    finally:
        engine.close()


@pytest.mark.parametrize('failure', ['late', 'cancel'])
def test_inflight_takeover_acceptance_does_not_commit_progress(failure):
    import time
    from sim2real.minimal.engine import Engine, MemoryRobot
    from sim2real.minimal.runner import LogicalClock
    cfg = load_config()
    clock = LogicalClock()
    cancelled = [False]
    robot = MemoryRobot(cfg, clock)
    engine = Engine(cfg, robot, original_ik=False, clock=clock,
                    cancelled=lambda: cancelled[0])
    try:
        robot.update()
        engine.authorize_offline()
        engine.phase = 'READY'
        engine.last_target = robot.q.copy()
        desired = robot.q.copy()
        desired[20] = 1.2
        engine.core.candidate = lambda *a, **kw: (desired, {})
        original_send = robot.send
        def send(*args, **kwargs):
            accepted = original_send(*args, **kwargs)
            if failure == 'late': time.sleep(.025)
            else: cancelled[0] = True
            return accepted
        robot.send = send
        engine.core.events.append('policy')
        assert engine.cycle() is None
        assert engine.phase == 'FAULT' and engine.takeover_pending
        assert robot.total_sent == 1  # accepted packet cannot be recalled
        assert engine.takeover_steps == engine.history_commits == 0
    finally:
        engine.close()
