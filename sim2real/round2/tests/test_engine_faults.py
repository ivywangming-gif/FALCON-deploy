"""Independent whole-Engine fault and acceptance-ledger tests.

Fast paths use the actual checked ONNX with the original observation/history math.
Fault doubles replace a single boundary; no SDK, DDS, robot NIC or IK solver is started.
"""

from __future__ import annotations

import copy
import json
from pathlib import Path
import sys
import time
from types import SimpleNamespace

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))
FAULT_RESULTS = []

from sim2real.minimal.config import load_config  # noqa: E402
from sim2real.minimal.engine import Engine, MemoryRobot  # noqa: E402
from sim2real.minimal.runtime_log import RuntimeLogger  # noqa: E402


class Clock:
    def __init__(self):
        self.now = 1.0

    def __call__(self):
        return self.now

    def advance(self, delta=0.02):
        self.now += delta


class RecordingLog:
    def __init__(self):
        self.records = []
        self.ok = True
        self.accept = True
        self.closed = False

    def healthy(self):
        return self.ok and not self.closed

    def record(self, record):
        self.records.append(copy.deepcopy(record))
        return self.accept

    def close(self):
        self.closed = True


@pytest.fixture(scope="module", autouse=True)
def write_fault_evidence():
    yield
    path = ROOT / "sim2real/round2/evidence/engine-fault-injection.json"
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(FAULT_RESULTS, indent=2) + "\n")


@pytest.fixture
def factory(request):
    created = []

    def make(*, prime=True, logger=None):
        config = load_config()
        clock = Clock()
        robot = MemoryRobot(config, clock=clock)
        log = RecordingLog() if logger is None else logger
        engine = Engine(config, robot, original_ik=False, clock=clock, logger=log)
        rig = SimpleNamespace(
            config=config,
            clock=clock,
            robot=robot,
            engine=engine,
            log=log,
            session=engine.core.session,
            case=request.node.name,
        )
        created.append(rig)
        if prime:
            robot.update()
            engine.authorize_offline()
            assert engine.phase == "HOLD"
            assert engine.cycle(budget=False)["kind"] == "cycle"
            tick(rig, key="i")
            assert engine.phase == "INITIALIZING" and engine.init_count == 1
        return rig

    yield make
    for rig in created:
        rig.engine.close()


def tick(rig, *, key=None, update=True, delta=0.02, budget=False):
    rig.clock.advance(delta)
    if update:
        rig.robot.update()
    if key is not None:
        rig.engine.input.keyboard(key)
    return rig.engine.cycle(budget=budget)


def numerical_state(engine):
    return dict(
        obs=copy.deepcopy(engine.core.obs_buf_dict),
        action=engine.core.last_policy_action.copy(),
        raw=None if engine.core.last_raw is None else engine.core.last_raw.copy(),
        model_input=None
        if engine.core.last_input is None
        else engine.core.last_input.copy(),
        reference=engine.core.ref_upper_dof_pos.copy(),
        policy_phase=engine.core.phase,
        phase_time=engine.core.phase_time.copy(),
        init_count=engine.init_count,
        history_commits=engine.history_commits,
        last_target=None if engine.last_target is None else engine.last_target.copy(),
    )


def assert_numerical_equal(engine, previous):
    actual = numerical_state(engine)
    assert actual.keys() == previous.keys()
    for name, value in previous.items():
        if isinstance(value, dict):
            assert actual[name].keys() == value.keys()
            for field, arr in value.items():
                np.testing.assert_array_equal(
                    actual[name][field], arr, err_msg=name + "/" + field
                )
        elif isinstance(value, np.ndarray):
            np.testing.assert_array_equal(actual[name], value, err_msg=name)
        else:
            assert actual[name] == value, name


def assert_fault_latched(rig, sent_before, state_before, *, delta_sent=0, reason=None):
    engine = rig.engine
    assert engine.phase == "FAULT", engine.last_record
    assert rig.robot.total_sent == sent_before + delta_sent
    if reason is not None:
        assert reason in engine.reason, engine.reason
    faults = [row for row in engine.ring if row["kind"] == "fault"]
    assert faults and faults[-1]["sent"] == rig.robot.total_sent
    assert faults[-1]["reason"] and np.isfinite(faults[-1]["time"])
    assert_numerical_equal(engine, state_before)
    fault_reason = engine.reason
    fault_time = faults[-1]["time"]
    # A fresh valid frame, authority, and public lifecycle input cannot recover FAULT.
    rig.robot.control_confirmed = True
    rig.robot.fail_send = False
    rig.robot.delay = 0
    engine.core.session = rig.session
    for key in ("i", "]", "o", "]"):
        rig.clock.advance()
        rig.robot.update()
        engine.authorize_offline()
        engine.input.keyboard(key)
        assert engine.cycle(budget=False) is None
        assert engine.phase == "FAULT" and engine.reason == fault_reason
        assert rig.robot.total_sent == sent_before + delta_sent
        assert_numerical_equal(engine, state_before)
    FAULT_RESULTS.append(
        dict(
            case=rig.case,
            phase="FAULT",
            fault_time=fault_time,
            reason=fault_reason,
            sent_before=sent_before,
            sent_after=rig.robot.total_sent,
            accepted_packet_delta=delta_sent,
            history_before=state_before["history_commits"],
            history_after=engine.history_commits,
            init_count_before=state_before["init_count"],
            init_count_after=engine.init_count,
            numerical_state_unchanged=True,
            fault_record_in_memory_ring=True,
            rejected_recovery_attempts=4,
            evidence_scope="whole Engine + actual ONNX + memory transport; injected boundary, no DDS/IK",
        )
    )


def valid_data(rig):
    data = np.zeros((1, 141), dtype=np.float64)
    data[0, 3] = 1
    data[0, 7:36] = rig.robot.q
    return data


def test_missing_first_frame_faults_at_500ms_and_never_sends(factory):
    rig = factory(prime=False)
    previous = numerical_state(rig.engine)
    for _ in range(24):
        assert tick(rig, update=False) is None
        assert rig.engine.phase == "WAITING" and rig.robot.total_sent == 0
    rig.clock.now = 1.5
    rig.engine.cycle(budget=False)
    assert_fault_latched(rig, 0, previous, reason="first state timeout")


def test_delayed_first_frame_within_deadline_can_authorize(factory):
    rig = factory(prime=False)
    for _ in range(20):
        tick(rig, update=False)
    assert rig.engine.phase == "WAITING"
    rig.clock.now = 1.48
    rig.robot.update()
    rig.engine.authorize_offline()
    record = rig.engine.cycle(budget=False)
    assert record["kind"] == "cycle" and rig.engine.phase == "HOLD"
    assert rig.robot.total_sent == 1 and rig.engine.history_commits == 1


def test_feedback_arriving_after_first_fault_cannot_autorecover(factory):
    rig = factory(prime=False)
    previous = numerical_state(rig.engine)
    rig.clock.now = 1.5
    rig.engine.cycle(budget=False)
    rig.clock.advance()
    rig.robot.update()
    assert_fault_latched(rig, 0, previous, reason="first state timeout")


@pytest.mark.parametrize(
    "failure",
    [
        "nan",
        "inf",
        "dimension",
        "quaternion",
        "mode",
        "health",
        "position",
        "velocity",
        "tilt",
        "control",
    ],
)
def test_whole_engine_invalid_state_and_control_reject_before_send(factory, failure):
    rig = factory()
    previous, sent = numerical_state(rig.engine), rig.robot.total_sent
    rig.clock.advance()
    data = valid_data(rig)
    kwargs = dict(tick=rig.robot.tick + 20, mode_machine=5)
    if failure == "nan":
        data[0, 7] = np.nan
    elif failure == "inf":
        data[0, 42] = np.inf
    elif failure == "dimension":
        data = np.zeros((1, 140))
    elif failure == "quaternion":
        data[0, 3] = 0
    elif failure == "mode":
        kwargs["mode_machine"] = 6
    elif failure == "health":
        kwargs["motor_status"] = (1,) + (0,) * 28
    elif failure == "position":
        data[0, 7] = rig.config["motor_pos_upper_limit_list"][0] + 0.2
    elif failure == "velocity":
        data[0, 42] = rig.config["motor_vel_limit_list"][0] + 0.2
    elif failure == "tilt":
        data[0, 3:7] = [np.cos(0.5), np.sin(0.5), 0, 0]
    elif failure == "control":
        rig.robot.control_confirmed = False
    rig.robot.receiver.ingest(data, **kwargs)
    assert rig.engine.cycle(budget=False) is None
    assert_fault_latched(rig, sent, previous)


@pytest.mark.parametrize(
    "failure", ["stale", "source_repeat", "source_out_of_order", "callback_drop"]
)
def test_whole_engine_feedback_progress_watchdog_faults_and_latches(factory, failure):
    rig = factory()
    if failure == "source_repeat":
        previous_tick = rig.robot.tick
        for _ in range(5):
            previous, sent = numerical_state(rig.engine), rig.robot.total_sent
            rig.clock.advance()
            rig.robot.receiver.ingest(
                valid_data(rig), tick=previous_tick, mode_machine=5
            )
            rig.engine.cycle(budget=False)
            if rig.engine.phase == "FAULT":
                break
        else:
            pytest.fail("duplicate source tick refreshed feedback forever")
    else:
        previous, sent = numerical_state(rig.engine), rig.robot.total_sent
        if failure == "stale":
            rig.clock.advance(0.08)
        elif failure == "source_out_of_order":
            rig.clock.advance()
            rig.robot.receiver.ingest(
                valid_data(rig), tick=rig.robot.tick - 20, mode_machine=5
            )
        elif failure == "callback_drop":
            rig.clock.advance(0.08)
            rig.robot.update()
        rig.engine.cycle(budget=False)
    assert_fault_latched(rig, sent, previous)


def test_single_lost_feedback_frame_reuses_only_bounded_fresh_snapshot(factory):
    rig = factory()
    before = rig.robot.total_sent
    assert tick(rig, update=False)["kind"] == "cycle"
    assert rig.robot.total_sent == before + 1
    assert tick(rig)["kind"] == "cycle"
    assert rig.engine.phase == "INITIALIZING"
    assert rig.robot.total_sent == before + 2


def test_three_late_periods_skip_candidates_then_fault_without_commits(factory):
    rig = factory()
    previous, sent = numerical_state(rig.engine), rig.robot.total_sent
    for count in range(1, 4):
        assert tick(rig, delta=0.03, budget=True) is None
        assert rig.robot.total_sent == sent
        assert_numerical_equal(rig.engine, previous)
        periods = [row for row in rig.engine.ring if row["kind"] == "period_miss"]
        assert periods[-1]["count"] == count
        assert periods[-1]["period_s"] > 0.025
        assert rig.engine.phase == ("FAULT" if count == 3 else "INITIALIZING")
    assert_fault_latched(rig, sent, previous, reason="sampling intervals")


def test_one_late_period_is_recorded_and_normal_period_resets_counter(factory):
    rig = factory()
    previous, sent = numerical_state(rig.engine), rig.robot.total_sent
    assert tick(rig, delta=0.03, budget=True) is None
    assert rig.engine.phase == "INITIALIZING" and rig.engine.period_misses == 1
    assert rig.robot.total_sent == sent
    assert_numerical_equal(rig.engine, previous)
    assert tick(rig, budget=True)["kind"] == "cycle"
    assert rig.engine.period_misses == 0
    assert rig.robot.total_sent == sent + 1
    assert rig.engine.init_count == previous["init_count"] + 1


def test_monotonic_clock_regression_faults_without_command(factory):
    rig = factory()
    previous, sent = numerical_state(rig.engine), rig.robot.total_sent
    rig.clock.now -= 0.01
    rig.engine.cycle(budget=False)
    assert_fault_latched(rig, sent, previous, reason="clock")


@pytest.mark.parametrize(
    "failure", ["silence", "gap_then_fresh_neutral", "gap_then_held_start"]
)
def test_remote_loss_or_reconnect_cannot_hide_timeout_and_reenter_control(
    factory, failure
):
    rig = factory()
    rig.engine.input.remote(0, [0, 0, 0], rig.clock())
    # Keep actual Engine/state updates running; isolate remote silence from
    # feedback/callback and scheduler timeout faults.
    for _ in range(3):
        assert tick(rig, delta=0.019)["kind"] == "cycle"
    previous, sent = numerical_state(rig.engine), rig.robot.total_sent
    rig.clock.advance(0.019)
    rig.robot.update()
    if failure != "silence":
        rig.engine.input.remote(
            0 if failure == "gap_then_fresh_neutral" else 4, [0, 0, 0], rig.clock()
        )
    assert rig.engine.cycle(budget=False) is None
    assert_fault_latched(rig, sent, previous, reason="remote")


def test_tick_wrap_remains_valid_but_frozen_source_does_not(factory):
    rig = factory(prime=False)
    rig.robot.tick = 2**32 - 30
    rig.robot.update()
    rig.engine.authorize_offline()
    assert rig.engine.cycle(budget=False)["kind"] == "cycle"
    assert tick(rig)["kind"] == "cycle"
    assert rig.robot.tick == 10 and rig.engine.phase == "HOLD"


class FaultSession:
    def __init__(self, real, failure):
        self.real = real
        self.failure = failure

    def run(self, *args, **kwargs):
        if self.failure == "exception":
            raise RuntimeError("injected ONNX native error")
        if self.failure == "nan":
            return [np.full((1, 29), np.nan, dtype=np.float32)]
        if self.failure == "shape":
            return [np.zeros((1, 28), dtype=np.float32)]
        if self.failure == "dtype":
            return [np.zeros((1, 29), dtype=np.float64)]
        if self.failure == "finite_stall":
            # A finite returning stall verifies deadline rejection after native return.
            # It is deliberately not a claim of preempting an indefinitely hung C call.
            time.sleep(0.025)
        return self.real.run(*args, **kwargs)


@pytest.mark.parametrize(
    "failure", ["exception", "nan", "shape", "dtype", "finite_stall"]
)
def test_actual_model_boundary_faults_never_commit_candidate(factory, failure):
    rig = factory()
    previous, sent = numerical_state(rig.engine), rig.robot.total_sent
    rig.engine.core.session = FaultSession(rig.session, failure)
    assert tick(rig, budget=failure == "finite_stall") is None
    assert_fault_latched(rig, sent, previous)


@pytest.mark.parametrize("failure", ["false", "exception", "accepted_after_20ms"])
def test_write_rejection_and_late_accept_keep_policy_and_init_uncommitted(
    factory, failure, monkeypatch
):
    rig = factory()
    previous, sent = numerical_state(rig.engine), rig.robot.total_sent
    if failure == "false":
        rig.robot.fail_send = True
    elif failure == "exception":

        def reject(*args):
            raise OSError("injected Write exception")

        monkeypatch.setattr(rig.robot, "send", reject)
    else:
        rig.robot.delay = 0.025
    assert tick(rig, budget=failure == "accepted_after_20ms") is None
    if failure == "accepted_after_20ms":
        late = [row for row in rig.engine.ring if row["kind"] == "late_accept"]
        assert len(late) == 1 and late[0]["sent"] == sent + 1
        assert late[0]["timing"]["end_to_end_s"] >= 0.02
    assert_fault_latched(
        rig, sent, previous, delta_sent=int(failure == "accepted_after_20ms")
    )


@pytest.mark.parametrize(
    "failure",
    [
        "control_loss",
        "invalid_frame",
        "mode_change",
        "stale",
        "position_spike",
        "velocity_spike",
        "tilt_spike",
    ],
)
def test_final_gate_rechecks_changes_during_real_onnx_candidate(
    factory, failure, monkeypatch
):
    rig = factory()
    previous, sent = numerical_state(rig.engine), rig.robot.total_sent
    candidate = rig.engine.core.candidate

    def inject_after_candidate(*args, **kwargs):
        result = candidate(*args, **kwargs)
        if failure == "control_loss":
            rig.robot.control_confirmed = False
        elif failure == "invalid_frame":
            rig.robot.receiver.ingest(
                np.full((1, 141), np.nan), tick=100, mode_machine=5
            )
        elif failure == "mode_change":
            rig.robot.receiver.ingest(valid_data(rig), tick=100, mode_machine=7)
        elif failure == "stale":
            rig.clock.advance(0.08)
        else:
            data = valid_data(rig)
            if failure == "position_spike":
                data[0, 7] = rig.config["motor_pos_upper_limit_list"][0] + 0.2
            elif failure == "velocity_spike":
                data[0, 42] = rig.config["motor_vel_limit_list"][0] + 0.2
            else:
                data[0, 3:7] = [np.cos(0.5), np.sin(0.5), 0, 0]
            rig.robot.receiver.ingest(data, tick=100, mode_machine=5)
        return result

    monkeypatch.setattr(rig.engine.core, "candidate", inject_after_candidate)
    assert tick(rig) is None
    assert_fault_latched(rig, sent, previous)


@pytest.mark.parametrize("bad", [None, np.zeros(28), np.full(29, np.nan)])
def test_invalid_transport_acceptance_receipt_cannot_commit_policy(
    factory, bad, monkeypatch
):
    rig = factory()
    previous, sent = numerical_state(rig.engine), rig.robot.total_sent
    actual_send = rig.robot.send

    def corrupt_receipt(*args):
        assert actual_send(*args) is True
        rig.robot.last_accepted_target = bad
        return True

    monkeypatch.setattr(rig.robot, "send", corrupt_receipt)
    assert tick(rig) is None
    assert_fault_latched(rig, sent, previous, delta_sent=1)


def ready_and_activate(rig):
    while rig.engine.phase == "INITIALIZING":
        assert tick(rig)["kind"] == "cycle"
        assert rig.engine.init_count <= 501
    assert rig.engine.phase == "READY" and rig.engine.init_count == 501
    assert tick(rig, key="]")["kind"] == "cycle"
    assert rig.engine.phase == "ACTIVE"


def test_complete_501_samples_500_period_flow_pause_preserves_pd_and_active_balance(
    factory,
):
    rig = factory()
    ready_and_activate(rig)
    rig.engine.core.stand_command[:] = 1
    rig.engine.core.lin_vel_command[:] = [0.2, -0.1]
    rig.engine.core.ang_vel_command[:] = 0.2
    kp, kd = rig.engine.kp.copy(), rig.engine.kd.copy()
    before = rig.robot.total_sent
    record = tick(rig, key="o")
    assert record["kind"] == "cycle" and rig.engine.phase == "ACTIVE"
    assert rig.robot.total_sent == before + 1
    assert rig.engine.core.stand_command[0, 0] == 0
    np.testing.assert_array_equal(rig.engine.core.lin_vel_command, [[0, 0]])
    np.testing.assert_array_equal(rig.engine.core.ang_vel_command, [[0]])
    np.testing.assert_array_equal(rig.engine.kp, kp)
    np.testing.assert_array_equal(rig.engine.kd, kd)
    assert rig.engine.core.command_sender.no_action == 0
    assert rig.engine.core.command_sender.kp_level == 1
    assert record["kp"] == kp.tolist() and record["kd"] == kd.tolist()


def established_remote_walk(rig):
    """Complete unchanged initialization/takeover, then use actual remote input."""
    ready_and_activate(rig)
    while rig.engine.takeover_pending:
        assert tick(rig) is not None, rig.engine.reason
    remote_tick(rig, 0)
    remote_tick(rig, 16)
    remote_tick(rig, 0, [0.2, 0.3, -0.2])
    assert rig.engine.core.stand_command[0, 0] == 1
    np.testing.assert_array_equal(rig.engine.core.lin_vel_command, [[0.3, -0.2]])


def remote_tick(rig, keys, axes=(0, 0, 0), *, delta=0.02):
    rig.clock.advance(delta)
    rig.robot.update()
    rig.engine.input.remote(keys, axes, rig.clock())
    return rig.engine.cycle(budget=False)


def assert_active_stance(rig, record):
    assert record is not None and rig.engine.phase == "ACTIVE", rig.engine.reason
    np.testing.assert_array_equal(rig.engine.core.stand_command, [[0]])
    np.testing.assert_array_equal(rig.engine.core.lin_vel_command, [[0, 0]])
    np.testing.assert_array_equal(rig.engine.core.ang_vel_command, [[0]])
    assert record["kp"] == rig.config["MOTOR_KP"]
    assert record["kd"] == rig.config["MOTOR_KD"]
    assert rig.engine.core.command_sender.kp_level == 1


def remote_silence(rig):
    # Small regular Engine cycles keep feedback/scheduling separate from the
    # missing remote. Only the final call crosses the existing60ms input age.
    for _ in range(3):
        assert tick(rig, delta=0.019) is not None
    return tick(rig, delta=0.019)


@pytest.mark.parametrize("standing", [False, True])
def test_established_remote_loss_reuses_active_pause_and_normal_pd(factory, standing):
    rig = factory()
    established_remote_walk(rig)
    if standing:
        remote_tick(rig, 16)
        remote_tick(rig, 0)
    commits, sent = rig.engine.history_commits, rig.robot.total_sent
    assert_active_stance(rig, remote_silence(rig))
    assert rig.engine.input.lost and not rig.engine.input.armed
    assert rig.robot.total_sent == sent + 4
    assert rig.engine.history_commits == commits + 4
    for _ in range(8):
        assert_active_stance(rig, tick(rig))
    assert rig.robot.total_sent == sent + 12
    assert sum(r["kind"] == "remote_lost" for r in rig.engine.ring) == 1


@pytest.mark.parametrize("keys", [0, 4])
def test_fresh_packet_before_cycle_cannot_hide_established_remote_gap(factory, keys):
    rig = factory()
    established_remote_walk(rig)
    for _ in range(3):
        tick(rig, delta=0.019)
    assert_active_stance(rig, remote_tick(rig, keys, delta=0.019))
    assert rig.engine.input.lost
    assert sum(r["kind"] == "remote_lost" for r in rig.engine.ring) == 1
    assert not any(r["kind"] == "remote_rearmed" for r in rig.engine.ring)


def test_gap_and_rearm_queued_in_same_cycle_preserve_loss_priority(factory):
    rig = factory()
    established_remote_walk(rig)
    for _ in range(3):
        tick(rig, delta=0.019)
    rig.clock.advance(0.019)
    rig.engine.input.remote(0, [0, 0, 0], rig.clock())
    rig.clock.advance(0.001)
    rig.engine.input.remote(4, [0, 0, 0], rig.clock())
    rig.robot.update()
    assert_active_stance(rig, rig.engine.cycle(budget=False))
    assert rig.engine.input.lost
    assert not any(r["kind"] == "remote_rearmed" for r in rig.engine.ring)


def test_remote_loss_during_unfinished_takeover_remains_hard_fault(factory):
    rig = factory()
    while rig.engine.phase == "INITIALIZING":
        tick(rig)
    rig.engine.input.remote(0, [0, 0, 0], rig.clock())
    tick(rig, key="]")
    assert rig.engine.phase == "ACTIVE" and rig.engine.takeover_pending
    for _ in range(2):
        assert tick(rig, delta=0.019) is not None
    previous, sent = numerical_state(rig.engine), rig.robot.total_sent
    assert tick(rig, delta=0.019) is None
    assert_fault_latched(rig, sent, previous, reason="remote")


def test_reconnect_needs_fresh_neutral_and_start_then_new_walk_command(factory):
    rig = factory()
    established_remote_walk(rig)
    assert_active_stance(rig, remote_silence(rig))
    for keys, axes in [(0, [0.2, 0.3, -0.2]), (4, [0.2, 0.3, -0.2]),
                       (4, [0, 0, 0]), (16, [0, 0, 0]), (0, [0, 0, 0]),
                       (4, [0, 0.3, 0]), (4, [0, 0, 0])]:
        assert_active_stance(rig, remote_tick(rig, keys, axes))
        assert rig.engine.input.lost
    assert_active_stance(rig, remote_tick(rig, 0))
    assert rig.engine.input.lost
    assert_active_stance(rig, remote_tick(rig, 4))
    assert not rig.engine.input.lost and rig.engine.input.armed
    assert sum(r["kind"] == "remote_rearmed" for r in rig.engine.ring) == 1
    assert_active_stance(rig, remote_tick(rig, 4))  # held START is not a walk toggle
    assert_active_stance(rig, remote_tick(rig, 0, [0, 0.3, 0]))
    remote_tick(rig, 16)
    remote_tick(rig, 0, [0, -0.2, 0])
    assert rig.engine.core.stand_command[0, 0] == 1
    np.testing.assert_array_equal(rig.engine.core.lin_vel_command, [[-0.2, 0]])


def test_stale_or_superseded_rearm_request_cannot_clear_loss_latch(factory):
    rig = factory()
    established_remote_walk(rig)
    assert_active_stance(rig, remote_silence(rig))
    assert_active_stance(rig, remote_tick(rig, 0))
    # Several received frames may precede one controller cycle. A valid
    # neutral START cannot authorize a later non-neutral packet in that batch.
    rig.clock.advance(0.01)
    rig.engine.input.remote(4, [0, 0, 0], rig.clock())
    rig.clock.advance(0.01)
    rig.engine.input.remote(0, [0, 0.4, 0], rig.clock())
    rig.robot.update()
    assert_active_stance(rig, rig.engine.cycle(budget=False))
    assert rig.engine.input.lost
    # A new silence must also erase any earlier neutral qualification.
    remote_tick(rig, 0)
    remote_silence(rig)
    assert_active_stance(rig, remote_tick(rig, 4))
    assert rig.engine.input.lost


def test_other_inputs_cannot_resume_remote_latched_motion_but_shutdown_wins(factory):
    from sim2real.commands import Command, apply_command

    rig = factory()
    established_remote_walk(rig)
    assert_active_stance(rig, remote_silence(rig))
    rig.engine.input.keyboard("]")
    apply_command(rig.engine, Command.create("stand", True, clock=rig.clock))
    apply_command(rig.engine, Command.create("velocity", [0.4, 0.2, 0.3], clock=rig.clock))
    assert_active_stance(rig, tick(rig))
    assert rig.engine.input.lost
    sent = rig.robot.total_sent
    assert tick(rig, key="Escape") is None
    assert rig.engine.phase == "SHUTDOWN" and rig.robot.total_sent == sent


@pytest.mark.parametrize("failure", ["state_stale", "control", "send", "candidate_nan"])
def test_remote_loss_does_not_weaken_other_faults_or_allow_rearm(factory, failure, monkeypatch):
    rig = factory()
    established_remote_walk(rig)
    assert_active_stance(rig, remote_silence(rig))
    previous, sent = numerical_state(rig.engine), rig.robot.total_sent
    if failure == "state_stale":
        result = tick(rig, delta=0.08, update=False)
    else:
        if failure == "control":
            rig.robot.control_confirmed = False
        elif failure == "send":
            rig.robot.fail_send = True
        else:
            monkeypatch.setattr(rig.engine.core, "candidate", lambda *a, **k: (np.full(29, np.nan), {}))
        result = tick(rig)
    assert result is None
    assert_fault_latched(rig, sent, previous)
    for keys in (0, 4, 0, 16):
        assert remote_tick(rig, keys) is None
        assert rig.engine.phase == "FAULT" and rig.robot.total_sent == sent


@pytest.mark.parametrize("failure", ["state_invalidated", "control_revoked"])
def test_remote_pause_keeps_original_final_send_recheck(factory, failure, monkeypatch):
    rig = factory()
    established_remote_walk(rig)
    assert_active_stance(rig, remote_silence(rig))
    previous, sent = numerical_state(rig.engine), rig.robot.total_sent
    candidate = rig.engine.core.candidate

    def invalidate(*args, **kwargs):
        result = candidate(*args, **kwargs)
        if failure == "control_revoked":
            rig.robot.control_confirmed = False
        else:
            rig.robot.receiver.ingest(np.full((1, 141), np.nan), tick=rig.robot.tick + 20)
        return result

    monkeypatch.setattr(rig.engine.core, "candidate", invalidate)
    assert tick(rig) is None
    assert_fault_latched(rig, sent, previous)


@pytest.mark.parametrize("phase", ["INITIALIZING", "READY"])
def test_pause_before_activation_returns_hold_and_requires_initialization(
    factory, phase
):
    rig = factory()
    if phase == "READY":
        while rig.engine.phase == "INITIALIZING":
            tick(rig)
    assert rig.engine.phase == phase
    assert tick(rig, key="o")["kind"] == "cycle"
    assert rig.engine.phase == "HOLD"
    assert tick(rig, key="]")["kind"] == "cycle"
    assert rig.engine.phase == "HOLD"
    assert rig.engine.core.command_sender.kp_level == 1


def test_shutdown_beats_start_and_initialize_and_cannot_restart(factory):
    rig = factory()
    previous, sent = numerical_state(rig.engine), rig.robot.total_sent
    for key in ("i", "]", "Escape"):
        rig.engine.input.keyboard(key)
    assert tick(rig) is None
    assert rig.engine.phase == "SHUTDOWN" and rig.robot.total_sent == sent
    assert_numerical_equal(rig.engine, previous)
    input_records = [row for row in rig.engine.ring if row["kind"] == "input"]
    assert "shutdown" in input_records[-1]["events"]
    rig.engine.authorize_offline()
    assert tick(rig, key="]") is None
    assert rig.engine.phase == "SHUTDOWN" and rig.robot.total_sent == sent


@pytest.mark.parametrize(
    "failure",
    ["unhealthy_before_cycle", "record_rejected", "unhealthy_during_candidate"],
)
def test_logger_failures_stop_whole_engine_and_keep_memory_fault_evidence(
    factory, failure, monkeypatch
):
    rig = factory()
    previous, sent = numerical_state(rig.engine), rig.robot.total_sent
    if failure == "unhealthy_before_cycle":
        rig.log.ok = False
    elif failure == "record_rejected":
        rig.log.accept = False
    else:
        candidate = rig.engine.core.candidate

        def fail_log_after_candidate(*args, **kwargs):
            result = candidate(*args, **kwargs)
            rig.log.ok = False
            return result

        monkeypatch.setattr(rig.engine.core, "candidate", fail_log_after_candidate)
    assert tick(rig) is None
    assert_fault_latched(rig, sent, previous)


@pytest.mark.parametrize("when", ["before_cycle", "during_candidate"])
def test_integrity_fault_stops_engine_before_send_without_candidate_commit(
    factory, when, monkeypatch
):
    rig = factory()
    previous, sent = numerical_state(rig.engine), rig.robot.total_sent

    class IntegrityFlag:
        problem = None

        def check(self):
            return self.problem

        def close(self):
            pass

    flag = IntegrityFlag()
    rig.engine.integrity = flag
    if when == "before_cycle":
        flag.problem = "injected resource/configuration integrity drift"
    else:
        candidate = rig.engine.core.candidate

        def change_integrity_after_candidate(*args, **kwargs):
            result = candidate(*args, **kwargs)
            flag.problem = "injected resource/configuration integrity drift"
            return result

        monkeypatch.setattr(
            rig.engine.core, "candidate", change_integrity_after_candidate
        )
    assert tick(rig) is None
    assert_fault_latched(rig, sent, previous, reason="integrity")


def test_runtime_logger_actual_disk_budget_failure_faults_before_next_send(
    factory, tmp_path
):
    logger = RuntimeLogger(tmp_path / "too-small.jsonl", max_bytes=16)
    rig = factory(prime=False, logger=logger)
    logger.record({"kind": "force_disk_budget", "payload": "a" * 128})
    deadline = time.monotonic() + 1
    while logger.error is None and time.monotonic() < deadline:
        time.sleep(0.002)
    assert "budget" in logger.error
    rig.robot.update()
    rig.engine.authorize_offline()
    previous, sent = numerical_state(rig.engine), rig.robot.total_sent
    rig.engine.cycle(budget=False)
    assert_fault_latched(rig, sent, previous)
    assert len(logger.ring) <= 128


def test_log_failure_after_acceptance_records_fault_and_preserves_acceptance_ledger(
    factory, monkeypatch
):
    rig = factory()
    sent = rig.robot.total_sent
    commits = rig.engine.history_commits
    original_record = rig.log.record

    def reject_final_cycle(record):
        original_record(record)
        return record["kind"] != "cycle"

    monkeypatch.setattr(rig.log, "record", reject_final_cycle)
    tick(rig)
    assert rig.engine.phase == "FAULT"
    assert rig.robot.total_sent == sent + 1
    assert rig.engine.history_commits == commits + 1
    # The packet was accepted before logging failed; only future progress is frozen.
    accepted_state = numerical_state(rig.engine)
    assert_fault_latched(rig, sent, accepted_state, delta_sent=1, reason="log")


def test_close_is_idempotent_and_no_command_after_close(factory):
    rig = factory()
    previous, sent = numerical_state(rig.engine), rig.robot.total_sent
    rig.engine.close()
    rig.engine.close()
    assert rig.engine.closed and rig.robot.closed and rig.log.closed
    assert rig.engine.phase == "SHUTDOWN"
    assert rig.robot.receiver.snapshot() is not None
    assert tick(rig, key="]") is None
    assert rig.robot.total_sent == sent
    assert_numerical_equal(rig.engine, previous)


def test_real_robot_mode_is_rejected_before_core_model_or_network(factory):
    cfg = load_config()
    robot = SimpleNamespace(mode="real")
    with pytest.raises(PermissionError, match="independent laboratory review"):
        Engine(cfg, robot, original_ik=False)


def test_fault_records_are_json_serializable_and_ring_is_bounded(factory):
    rig = factory()
    previous, sent = numerical_state(rig.engine), rig.robot.total_sent
    rig.robot.fail_send = True
    tick(rig)
    assert_fault_latched(rig, sent, previous)
    json.dumps(list(rig.engine.ring), allow_nan=False)
    for index in range(200):
        rig.engine.record({"kind": "diagnostic", "sequence": index})
    assert len(rig.engine.ring) == 128
