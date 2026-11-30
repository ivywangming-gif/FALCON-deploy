"""Independent input tests through public keyboard/remote parsing.

One real original IK and actual ONNX session are constructed. No SDK factory or
network-capable object is initialized. Test assertions concern original input
semantics, not a claim of trained Cartesian workspace or wrist-yaw tracking.
"""

from __future__ import annotations

import ast
import copy
import hashlib
import json
import logging
from pathlib import Path
import sys
import time
from types import ModuleType, SimpleNamespace

import numpy as np
import pytest

from sim2real.minimal.config import load_config
from sim2real.minimal.engine import Engine, Input, MemoryRobot, OfflinePolicy


ROOT = Path(__file__).resolve().parents[3]
A = ROOT / "tests/reference_original/sim2real"
ORIGINAL_MODEL = ROOT / "sim2real/models/falcon/g1_29dof.onnx"


class Clock:
    def __init__(self):
        self.now = 1.0

    def __call__(self):
        return self.now


@pytest.fixture(scope="module")
def original_core():
    core = OfflinePolicy(load_config(), original_ik=True)
    state = copy.deepcopy(core.transaction_state())
    return core, state


@pytest.fixture
def core(original_core):
    core, baseline = original_core
    core.restore(copy.deepcopy(baseline))
    core.events = []
    core.stand_command[:] = 0
    core.lin_vel_command[:] = 0
    core.ang_vel_command[:] = 0
    core.waist_dofs_command[:] = 0
    core.base_height_command[:] = core.desired_base_height
    core.command_sender.kp_level = 1.0
    core.command_sender.no_action = 0
    core.use_policy_action = False
    core.get_ready_state = False
    core.init_count = 0
    core.EE_left_x = core.EE_right_x = 0.30
    core.EE_left_y, core.EE_right_y = 0.13, -0.13
    core.EE_left_z = core.EE_right_z = 0.08
    core.degrees = 0
    core.theta = 0.0
    core.EE_left_R = np.eye(3)
    core.EE_right_R = np.eye(3)
    core.update_waypoints()
    return core


@pytest.fixture
def remote(core):
    clock = Clock()
    inputs = Input(core, clock=clock)
    inputs.remote(0, [0, 0, 0], clock())
    assert inputs.armed
    return inputs, clock


def packet(remote, keys, axes=(0, 0, 0), dt=0.02):
    inputs, clock = remote
    clock.now += dt
    inputs.remote(keys, axes, clock())


def key_pulse(remote, keys):
    packet(remote, keys)
    packet(remote, 0)


@pytest.mark.parametrize(
    "key,event",
    [("i", "initialize"), ("]", "policy"), ("o", "pause"), ("Escape", "shutdown")],
)
def test_keyboard_lifecycle_is_queued_without_mutating_gains(core, key, event):
    gains = (core.config["MOTOR_KP"][:], core.config["MOTOR_KD"][:])
    Input(core).keyboard(key)
    assert core.events == [event]
    assert not core.use_policy_action
    assert not core.get_ready_state
    assert core.command_sender.no_action == 0
    assert gains == (core.config["MOTOR_KP"], core.config["MOTOR_KD"])


@pytest.mark.parametrize(
    "mask,event", [(1280, "initialize"), (4, "policy"), (2560, "pause")]
)
def test_remote_lifecycle_enters_same_queue(core, remote, mask, event):
    packet(remote, mask)
    assert core.events == [event]
    assert core.command_sender.no_action == 0


def test_remote_select_is_not_shutdown(core, remote):
    packet(remote, 8)
    assert core.events == []


def test_remote_r2_toggles_original_stance_walk_semantics(core, remote):
    assert core.stand_command[0, 0] == 0
    core.base_height_command[:] = 0.65
    key_pulse(remote, 16)
    assert core.stand_command[0, 0] == 1
    assert core.base_height_command[0, 0] == 0.75
    packet(remote, 0, [0.2, 0.4, -0.3])
    np.testing.assert_allclose(core.lin_vel_command, [[0.4, -0.2]])
    np.testing.assert_allclose(core.ang_vel_command, [[0.3]])
    packet(remote, 16)
    assert core.stand_command[0, 0] == 0
    np.testing.assert_array_equal(core.lin_vel_command, [[0, 0]])
    np.testing.assert_array_equal(core.ang_vel_command, [[0]])


def test_remote_l2_zeroes_velocity_without_mode_change(core, remote):
    key_pulse(remote, 16)
    packet(remote, 0, [0.2, 0.4, -0.3])
    packet(remote, 32)
    assert core.stand_command[0, 0] == 1
    np.testing.assert_array_equal(core.lin_vel_command, [[0, 0]])
    np.testing.assert_array_equal(core.ang_vel_command, [[0]])
    assert core.events == []


@pytest.mark.parametrize(
    "key,expected",
    [("w", [0.1, 0]), ("s", [-0.1, 0]), ("a", [0, 0.1]), ("d", [0, -0.1])],
)
def test_keyboard_linear_motion_requires_walk_mode(core, key, expected):
    inputs = Input(core)
    inputs.keyboard(key)
    np.testing.assert_array_equal(core.lin_vel_command, [[0, 0]])
    inputs.keyboard("=")
    inputs.keyboard(key)
    np.testing.assert_allclose(core.lin_vel_command, [expected])


@pytest.mark.parametrize("key,expected", [("q", -0.1), ("e", 0.1)])
def test_keyboard_yaw_original_sign_and_no_stance_gate(core, key, expected):
    Input(core).keyboard(key)
    assert core.stand_command[0, 0] == 0
    assert core.ang_vel_command[0, 0] == expected


def test_keyboard_zero_preserves_walk_and_toggle_back_resets_velocity(core):
    inputs = Input(core)
    for key in ["=", "w", "a", "e", "z"]:
        inputs.keyboard(key)
    assert core.stand_command[0, 0] == 1
    np.testing.assert_array_equal(core.lin_vel_command, [[0, 0]])
    np.testing.assert_array_equal(core.ang_vel_command, [[0]])
    for key in ["w", "a", "e", "="]:
        inputs.keyboard(key)
    assert core.stand_command[0, 0] == 0
    np.testing.assert_array_equal(core.lin_vel_command, [[0, 0]])
    np.testing.assert_array_equal(core.ang_vel_command, [[0]])


def test_original_m_keyboard_shortcut_remains_observable(core):
    Input(core).keyboard("m")
    assert core.lin_vel_command[0, 0] == -1.0


@pytest.mark.parametrize("key,delta", [("1", 0.1), ("2", -0.1)])
def test_keyboard_height_changes_original_command_in_meters(core, key, delta):
    Input(core).keyboard(key)
    assert core.base_height_command[0, 0] == pytest.approx(0.75 + delta)


@pytest.mark.parametrize("key,delta", [(",", -0.2), (".", 0.2)])
def test_keyboard_waist_yaw_changes_radians(core, key, delta):
    Input(core).keyboard(key)
    np.testing.assert_allclose(core.waist_dofs_command, [[delta, 0, 0]])


@pytest.mark.parametrize("mask,delta", [(4608, 0.1), (16896, -0.1)])
def test_remote_height_commands_are_reachable(core, remote, mask, delta):
    packet(remote, mask)
    assert core.base_height_command[0, 0] == pytest.approx(0.75 + delta)


@pytest.mark.parametrize(
    "mask,axis,delta",
    [
        (32776, 0, -0.1),
        (8200, 0, 0.1),
        (4104, 2, -0.05),
        (16392, 2, 0.05),
        (6144, 2, -0.1),
        (18432, 2, 0.1),
    ],
)
def test_remote_waist_select_and_y_combinations(core, remote, mask, axis, delta):
    packet(remote, mask)
    expected = np.zeros((1, 3))
    expected[0, axis] = delta
    np.testing.assert_allclose(core.waist_dofs_command, expected)


@pytest.mark.parametrize(
    "mask,delta_left,delta_right",
    [
        (4097, [0.05, 0, 0], [0.05, 0, 0]),
        (16385, [-0.05, 0, 0], [-0.05, 0, 0]),
        (32769, [0, 0.02, 0], [0, -0.02, 0]),
        (8193, [0, -0.02, 0], [0, 0.02, 0]),
        (5120, [0, 0, 0.05], [0, 0, 0.05]),
        (17408, [0, 0, -0.05], [0, 0, -0.05]),
    ],
)
def test_dynamic_hand_position_combinations_update_real_pinocchio_goals(
    core, remote, mask, delta_left, delta_right
):
    packet(remote, mask)
    np.testing.assert_allclose(
        core.waypoints_left[0].translation, np.array([0.30, 0.13, 0.08]) + delta_left
    )
    np.testing.assert_allclose(
        core.waypoints_right[0].translation, np.array([0.30, -0.13, 0.08]) + delta_right
    )


@pytest.mark.parametrize("mask,degrees", [(33792, -5), (9216, 5)])
def test_hand_yaw_updates_goal_only_not_a_tracking_guarantee(
    core, remote, mask, degrees
):
    packet(remote, mask)
    theta = np.radians(degrees)
    assert core.degrees == degrees
    assert core.theta == theta
    for pose, angle in [
        (core.waypoints_left[0], -theta),
        (core.waypoints_right[0], theta),
    ]:
        expected = [
            [np.cos(angle), -np.sin(angle), 0],
            [np.sin(angle), np.cos(angle), 0],
            [0, 0, 1],
        ]
        np.testing.assert_allclose(pose.rotation, expected)
    # NoWrists original objective excludes its computed rotational_error.
    source = (A / "utils/arm_ik/robot_arm_ik_g1_23dof.py").read_text()
    tree = ast.parse(source)
    objective = next(
        n
        for n in ast.walk(tree)
        if isinstance(n, ast.Call)
        and isinstance(n.func, ast.Attribute)
        and n.func.attr == "minimize"
    )
    assert "rotation" not in ast.unparse(objective)


@pytest.mark.parametrize("mask", [4097, 16385, 32769, 8193, 5120, 17408, 33792, 9216])
def test_original_hand_key_reaches_real_ik_without_misclassifying_interpolation(
    core, remote, mask
):
    packet(remote, mask)
    state = np.zeros((1, 141))
    state[0, 3] = 1.0
    state[0, 7:36] = core.default_dof_angles
    # Isolate original IK/observation semantics; collision cost has its own tests.
    target, timing = core.candidate(state, collision_check=False)
    assert target.shape == (29,) and np.isfinite(target).all()
    assert timing["ik_s"] > 0
    assert np.isfinite(core.ref_upper_dof_pos).all()
    # A slowly interpolated goal may be far from the final UI waypoint. That is
    # not proof the current solver solution is unreachable or invalid.
    expected_left = (
        0.98 * np.array([0.30, 0.13, 0.08]) + 0.02 * core.waypoints_left[0].translation
    )
    np.testing.assert_allclose(core.upper_body_controller.current_L_tf, expected_left)


def test_remote_axis_signs_deadzone_and_stance_multiplication(core, remote):
    packet(remote, 0, [-0.5, 0.7, 0.4])
    np.testing.assert_array_equal(core.lin_vel_command, [[0, 0]])
    key_pulse(remote, 16)
    packet(remote, 0, [-0.5, 0.7, 0.4])
    np.testing.assert_allclose(core.lin_vel_command, [[0.7, 0.5]])
    np.testing.assert_allclose(core.ang_vel_command, [[-0.4]])
    packet(remote, 0, [0.1, -0.1, 0.099])
    np.testing.assert_array_equal(core.lin_vel_command, [[0, 0]])
    np.testing.assert_array_equal(core.ang_vel_command, [[0]])


def test_remote_axes_not_applied_while_button_is_held(core, remote):
    key_pulse(remote, 16)
    packet(remote, 0, [0.2, 0.3, 0.4])
    packet(remote, 1, [-0.8, 0.9, -0.7])
    np.testing.assert_allclose(core.lin_vel_command, [[0.3, -0.2]])
    np.testing.assert_allclose(core.ang_vel_command, [[-0.4]])


@pytest.mark.parametrize(
    "mask,event", [(4, "policy"), (1280, "initialize"), (2560, "pause")]
)
def test_remote_hold_produces_one_lifecycle_edge(core, remote, mask, event):
    for _ in range(20):
        packet(remote, mask)
    assert core.events == [event]
    key_pulse(remote, 0)
    packet(remote, mask)
    assert core.events == [event, event]


def test_remote_r2_hold_and_repress_do_not_toggle_every_cycle(core, remote):
    for _ in range(20):
        packet(remote, 16)
    assert core.stand_command[0, 0] == 1
    packet(remote, 0)
    packet(remote, 16)
    assert core.stand_command[0, 0] == 0


def test_changed_button_mask_releases_old_edge_without_neutral_packet(core, remote):
    packet(remote, 16)
    assert core.stand_command[0, 0] == 1
    packet(remote, 32)
    assert core.stand_command[0, 0] == 1
    packet(remote, 16)
    assert core.stand_command[0, 0] == 0
    # Original A accumulated stale per-button booleans until a neutral packet;
    # C explicitly fixes that missing-edge case while retaining normal mapping.


def test_remote_hand_hold_changes_goal_once(core, remote):
    for _ in range(20):
        packet(remote, 4097)
    assert core.EE_left_x == pytest.approx(0.35)


def test_initial_held_start_requires_neutral(core):
    clock = Clock()
    inputs = Input(core, clock=clock)
    inputs.remote(4, [0, 0, 0], clock())
    assert core.events == []
    assert not inputs.armed
    packet((inputs, clock), 0, [0.5, 0, 0])
    assert not inputs.armed
    packet((inputs, clock), 0)
    assert inputs.armed
    packet((inputs, clock), 4)
    assert core.events == ["policy"]


def test_remote_gap_latches_until_neutral_then_explicit_reauthorization(core, remote):
    key_pulse(remote, 16)
    packet(remote, 0, [0.2, 0.3, 0.4])
    packet(remote, 4, dt=0.1)
    assert not remote[0].armed
    assert core.events == ["input_lost"]
    np.testing.assert_array_equal(core.lin_vel_command, [[0, 0]])
    np.testing.assert_array_equal(core.ang_vel_command, [[0]])
    packet(remote, 4)
    assert core.events == ["input_lost"]
    packet(remote, 0)
    assert not remote[0].armed and remote[0].lost
    assert remote[0].recovery_pending
    np.testing.assert_array_equal(core.stand_command, [[0]])
    packet(remote, 4)
    assert core.events == ["input_lost", "remote_rearm"]
    # Input only requests authorization. Engine must validate/consume it; a
    # standalone parser cannot restore authority by seeing START.
    assert remote[0].lost and not remote[0].armed
    np.testing.assert_array_equal(core.lin_vel_command, [[0, 0]])
    np.testing.assert_array_equal(core.ang_vel_command, [[0]])


@pytest.mark.parametrize("mask", [2560 | 4, 2560 | 1280, 2560 | 16, 2560 | 8])
def test_conflicting_buttons_prioritize_stop_and_do_not_activate(core, remote, mask):
    packet(remote, mask)
    assert core.events == ["pause"]
    assert core.stand_command[0, 0] == 0


def test_original_unknown_whole_bitmask_is_not_subset_activated(core, remote):
    packet(remote, 4 | 16)
    assert core.events == []
    assert core.stand_command[0, 0] == 0


@pytest.mark.parametrize(
    "keys,axes",
    [
        (-1, [0, 0, 0]),
        (65536, [0, 0, 0]),
        (True, [0, 0, 0]),
        (4.0, [0, 0, 0]),
        (0, [0, 0]),
        (0, [np.nan, 0, 0]),
        (0, [0, np.inf, 0]),
        (0, [0, 0, 1.01]),
    ],
)
def test_invalid_remote_packet_is_rejected(core, remote, keys, axes):
    with pytest.raises(ValueError):
        packet(remote, keys, axes)
    assert core.events == []


@pytest.mark.parametrize("received_at", [float("nan"), float("inf"), -0.1, 0.5, 2.0])
def test_bad_remote_timestamps_cannot_refresh_input(core, remote, received_at):
    previous = remote[0].last_received
    with pytest.raises(ValueError):
        remote[0].remote(4, [0, 0, 0], received_at)
    assert remote[0].last_received == previous
    assert core.events == []


def test_duplicate_remote_timestamp_cannot_add_edge_or_refresh(core, remote):
    previous = remote[0].last_received
    remote[0].remote(4, [0, 0, 0], previous)
    assert core.events == []
    assert remote[0].last_received == previous


def test_recovered_fresh_remote_cannot_erase_gap_fault_before_cycle():
    clock = Clock()
    cfg = load_config()
    robot = MemoryRobot(cfg, clock)
    engine = Engine(cfg, robot, original_ik=False, clock=clock)
    try:
        robot.update()
        engine.authorize_offline()
        engine.input.remote(0, [0, 0, 0], clock())
        assert engine.cycle(budget=False) is not None
        # The next fresh packet arrives before Engine has had a chance to
        # observe the missing-input deadline. Input must preserve that fact.
        for _ in range(2):
            clock.now += 0.02
            robot.update()  # Feedback remains fresh while remote packets stop.
            assert engine.cycle(budget=False) is not None
        clock.now += 0.021  # Input just crosses60ms before the next cycle.
        engine.input.remote(4, [0, 0, 0], clock())
        robot.update()
        sent = robot.total_sent
        engine.cycle(budget=False)
        assert engine.phase == "FAULT"
        assert "input" in engine.reason.lower() or "remote" in engine.reason.lower()
        assert robot.total_sent == sent
        clock.now += 0.02
        engine.input.remote(0, [0, 0, 0], clock())
        robot.update()
        assert engine.cycle(budget=False) is None
        assert engine.phase == "FAULT" and robot.total_sent == sent
    finally:
        engine.close()


@pytest.mark.parametrize("key", ["4", "5", "6", "7", "0"])
def test_all_original_gain_keys_explicitly_rejected_without_pd_change(core, key):
    kp, kd = (
        copy.deepcopy(core.config["MOTOR_KP"]),
        copy.deepcopy(core.config["MOTOR_KD"]),
    )
    with pytest.raises(ValueError, match="gain"):
        Input(core).keyboard(key)
    assert core.command_sender.kp_level == 1
    assert core.config["MOTOR_KP"] == kp
    assert core.config["MOTOR_KD"] == kd


@pytest.mark.parametrize("mask", [34816, 10240, 33024, 8448, 2304])
def test_all_original_gain_combinations_explicitly_rejected(core, remote, mask):
    with pytest.raises(ValueError, match="gain"):
        packet(remote, mask)
    assert core.command_sender.kp_level == 1


def test_original_a_b_debug_reset_cannot_change_actual_pd(core, remote):
    kp, kd = core.config["MOTOR_KP"][:], core.config["MOTOR_KD"][:]
    packet(remote, 768)
    assert core.command_sender.kp_level == 1
    assert core.config["MOTOR_KP"] == kp and core.config["MOTOR_KD"] == kd


@pytest.mark.parametrize(
    "key,diagnostic,expected_fault",
    [("1", False, True), ("2", False, False), (".", False, False), ("1", True, False)],
)
def test_keyboard_commands_reach_default_training_envelope_guard(
    key, diagnostic, expected_fault
):
    clock = Clock()
    cfg = load_config()
    robot = MemoryRobot(cfg, clock)
    engine = Engine(cfg, robot, original_ik=False, clock=clock)
    try:
        robot.update()
        engine.authorize_offline()
        engine.input.keyboard(key)
        engine.cycle(budget=False, diagnostic_untrained=diagnostic)
        assert (engine.phase == "FAULT") is expected_fault
        if expected_fault:
            assert "training range" in engine.reason
            assert robot.total_sent == 0
    finally:
        engine.close()


def test_remote_nonzero_waist_pitch_reaches_guard_and_needs_diagnostic_mode():
    clock = Clock()
    cfg = load_config()
    robot = MemoryRobot(cfg, clock)
    engine = Engine(cfg, robot, original_ik=False, clock=clock)
    try:
        robot.update()
        engine.authorize_offline()
        engine.input.remote(0, [0, 0, 0], clock())
        clock.now += 0.02
        engine.input.remote(6144, [0, 0, 0], clock())
        robot.update()
        assert engine.core.waist_dofs_command[0, 2] == -0.1
        engine.cycle(budget=False)
        assert engine.phase == "FAULT"
        assert "training range" in engine.reason
        assert robot.total_sent == 0
    finally:
        engine.close()


def test_full_public_input_initialize_activate_walk_pause_resume_sequence():
    """Lifecycle/input integration with real ONNX and fixed-reference diagnosis.

    Original IK/hand goals are independently exercised above. This test does not
    claim hardware timing or balance and never bypasses input with a walk event.
    """
    clock = Clock()
    cfg = load_config()
    robot = MemoryRobot(cfg, clock)
    engine = Engine(cfg, robot, original_ik=False, clock=clock)
    try:
        robot.update()
        engine.authorize_offline()
        assert engine.phase == "HOLD"
        engine.input.keyboard("i")
        # Both endpoint samples: alpha=0..500/500, 500 nominal20ms intervals.
        for _ in range(501):
            clock.now += 0.02
            robot.update()
            record = engine.cycle(budget=False)
            assert record is not None, engine.reason
        assert engine.phase == "READY"
        assert engine.init_count == 501

        def advance(keys, axes=(0, 0, 0)):
            clock.now += 0.02
            engine.input.remote(keys, axes, clock())
            robot.update()
            result = engine.cycle(budget=False)
            assert result is not None, engine.reason
            return result

        advance(0)  # neutral arm
        advance(4)  # original Start
        assert engine.phase == "ACTIVE"
        assert engine.core.stand_command[0, 0] == 0
        advance(0)
        advance(16)  # original R2, not an injected walk event
        assert engine.core.stand_command[0, 0] == 1
        advance(0, [0, 0.2, 0])
        assert engine.core.lin_vel_command[0, 0] == 0.2
        commits = engine.history_commits
        sent = robot.total_sent
        kp, kd = engine.kp.copy(), engine.kd.copy()
        advance(2560 | 4)  # conflicting Start+B+Y must resolve to pause
        assert engine.phase == "ACTIVE"  # healthy active balancing continues
        assert engine.core.stand_command[0, 0] == 0
        np.testing.assert_array_equal(engine.core.lin_vel_command, [[0, 0]])
        np.testing.assert_array_equal(engine.core.ang_vel_command, [[0]])
        assert engine.history_commits == commits + 1
        assert robot.total_sent == sent + 1
        np.testing.assert_array_equal(engine.kp, kp)
        np.testing.assert_array_equal(engine.kd, kd)
        advance(0)
        advance(4)  # repeated policy request cannot remove healthy stance
        assert engine.phase == "ACTIVE" and engine.core.stand_command[0, 0] == 0
        advance(0)
        advance(16)  # R2 resumes walk mode
        advance(0, [0, 0.2, 0])
        assert engine.phase == "ACTIVE"
        assert engine.core.stand_command[0, 0] == 1
        assert engine.core.lin_vel_command[0, 0] == 0.2
    finally:
        engine.close()


def original_a_classes():
    """Execute archived original class AST, never its SDK-aware constructors.

    Original IK modules are compiled directly into a unique namespace. This
    creates no __pycache__ files in the permanent A reference directory.
    """
    import pinocchio as pin
    from termcolor import colored

    reference = ROOT / "tests/reference_original/manifest.json"
    manifest = json.loads(reference.read_text())
    for relative, expected in manifest["files"].items():
        assert hashlib.sha256((A / relative).read_bytes()).hexdigest() == expected
    assert hashlib.sha256(ORIGINAL_MODEL.read_bytes()).hexdigest() == manifest["model"]["sha256"]

    package_name = "falcon_round2_independent_original_ik"
    package = ModuleType(package_name)
    package.__path__ = [str(A / "utils/arm_ik")]
    sys.modules[package_name] = package
    previous_path = sys.path[:]
    try:
        for stem in ["weighted_moving_filter", "robot_arm_ik", "robot_arm_ik_g1_23dof"]:
            path = A / "utils/arm_ik" / (stem + ".py")
            name = package_name + "." + stem
            module = ModuleType(name)
            module.__file__ = str(path)
            module.__package__ = package_name
            sys.modules[name] = module
            exec(compile(path.read_text(), str(path), "exec"), module.__dict__)
    finally:
        sys.path[:] = previous_path

    namespace = dict(
        np=np, time=time, pin=pin, colored=colored, WirelessController_=object
    )
    math_path = A / "utils/math.py"
    exec(compile(math_path.read_text(), str(math_path), "exec"), namespace)
    robot_path = A / "utils/robot.py"
    robot_class = next(
        n
        for n in ast.parse(robot_path.read_text()).body
        if isinstance(n, ast.ClassDef) and n.name == "Robot"
    )
    exec(
        compile(
            ast.Module(body=[robot_class], type_ignores=[]), str(robot_path), "exec"
        ),
        namespace,
    )
    namespace["G1_29_ArmIK_NoWrists"] = sys.modules[
        package_name + ".robot_arm_ik_g1_23dof"
    ].G1_29_ArmIK_NoWrists
    class_sources = [
        ("rl_policy/base_policy.py", "BasePolicy"),
        ("rl_policy/dec_loco/dec_loco.py", "DecLocomotionPolicy"),
        ("rl_policy/loco_manip/loco_manip.py", "LocoManipPolicy"),
    ]
    ast_evidence = []
    for rel, class_name in class_sources:
        original = ast.parse((A / rel).read_text())
        class_node = next(
            n
            for n in original.body
            if isinstance(n, ast.ClassDef) and n.name == class_name
        )
        exec(
            compile(
                ast.Module(body=[class_node], type_ignores=[]), str(A / rel), "exec"
            ),
            namespace,
        )
        current_tree = ast.parse((Path(__file__).parents[2] / rel).read_text())
        current_class = next(
            n
            for n in current_tree.body
            if isinstance(n, ast.ClassDef) and n.name == class_name
        )
        current_methods = {
            n.name: n for n in current_class.body if isinstance(n, ast.FunctionDef)
        }
        for node in class_node.body:
            if not isinstance(node, ast.FunctionDef) or node.name == "__init__":
                continue
            # Lifecycle/gain handling overrides are declared separately in the
            # thin OfflinePolicy, not silently rewritten in these base classes.
            old = ast.dump(node, include_attributes=False)
            new = ast.dump(current_methods[node.name], include_attributes=False)
            ast_evidence.append(
                dict(
                    file=rel,
                    method=node.name,
                    identical=old == new,
                    original_ast_sha256=hashlib.sha256(old.encode()).hexdigest(),
                    current_ast_sha256=hashlib.sha256(new.encode()).hexdigest(),
                )
            )
    base = ast.parse((A / "rl_policy/base_policy.py").read_text())
    key_map = next(
        n.value
        for n in ast.walk(base)
        if isinstance(n, ast.Assign)
        and any(
            isinstance(t, ast.Attribute) and t.attr == "wc_key_map" for t in n.targets
        )
    )
    return namespace["LocoManipPolicy"], ast.literal_eval(key_map), ast_evidence


def test_independent_archived_a_dynamic_ik_onnx_intermediate_equivalence():
    """A expectations come from archived code, independent IK and ORT sessions.

    This is normal algorithm-path equivalence. Lifecycle initialization, normal
    pause, invalid input, collisions and failure policies intentionally differ
    and are verified by separate tests rather than hidden in an equality claim.
    """
    import onnxruntime as ort
    from sim2real.minimal.config import code_digest

    evidence_dir = Path(__file__).parents[1] / "evidence"
    evidence_dir.mkdir(exist_ok=True)
    start_digest = code_digest()
    cfg = load_config()
    Original, key_map, ast_evidence = original_a_classes()
    assert all(r["identical"] for r in ast_evidence)

    original = Original.__new__(Original)
    original.config = copy.deepcopy(cfg)
    original.logger = logging.getLogger("falcon.original.independent")
    captured_a = {}

    def capture_send(q, dq, tau, *_):
        captured_a["sent_target"] = np.array(q, copy=True)
        captured_a["sent_dq"] = np.array(dq, copy=True)
        captured_a["sent_tau"] = np.array(tau, copy=True)

    original.command_sender = SimpleNamespace(
        send_command=capture_send, kp_level=1.0, no_action=0
    )
    original._init_robot_config()
    original.num_lower_dofs = 15
    original._init_obs_config()
    original._init_command_components()
    original.last_policy_action = np.zeros((1, 29))
    original.scaled_policy_action = np.zeros((1, 29))
    original.policy_action_scale = 0.25
    original.residual_upper_body_action = True
    original.wc_key_map = key_map
    original.key_states = {}
    original.last_key_states = {}
    original.init_upper_body_controller()
    original.use_policy_action = True

    options = ort.SessionOptions()
    options.intra_op_num_threads = options.inter_op_num_threads = 1
    # The verified original model bytes feed a separate ORT session, never current outputs.
    session_a = ort.InferenceSession(
        ORIGINAL_MODEL.read_bytes(),
        sess_options=options,
        providers=["CPUExecutionProvider"],
    )

    def actual_original_onnx(observations):
        captured_a["model_input"] = observations["actor_obs"].copy()
        result = session_a.run(["action"], {"actor_obs": observations["actor_obs"]})[0]
        captured_a["raw_action"] = result.copy()
        return result

    original.policy = actual_original_onnx
    original_rl = original.rl_inference

    def capture_original_rl(data):
        result = original_rl(data)
        captured_a["residual_action"] = result.copy()
        return result

    original.rl_inference = capture_original_rl
    current = OfflinePolicy(copy.deepcopy(cfg), original_ik=True)
    current_rl = current.rl_inference
    captured_c = {}

    def capture_current_rl(data):
        result = current_rl(data)
        captured_c["residual_action"] = result.copy()
        return result

    current.rl_inference = capture_current_rl
    clock = Clock()
    input_c = Input(current, clock=clock)
    rng = np.random.default_rng(20261125)
    arrays = {
        "A_" + name: []
        for name in [
            "observation",
            "history",
            "model_input",
            "raw_action",
            "clipped_action",
            "scaled_action",
            "residual_action",
            "ik_reference",
            "unclipped_target",
            "sent_target",
            "kp",
            "kd",
        ]
    }
    arrays.update({"C_" + name: [] for name in [key[2:] for key in arrays]})
    arrays["state"] = []
    controls = []
    remote_events = {
        8: 4097,
        16: 32769,
        24: 5120,
        32: 9216,
        56: 16,
        60: 32,
        64: 16,
        68: 8200,
    }
    keyboard_events = {40: "2", 48: ".", 70: "q"}
    for index in range(72):
        clock.now += 0.02
        mask = remote_events.get(index, 0)
        axes = [0.2, 0.3, -0.4] if 57 <= index < 64 else [0, 0, 0]
        original.wc_msg = SimpleNamespace(keys=mask, lx=axes[0], ly=axes[1], rx=axes[2])
        original.process_joystick_input()  # Original full bitmask/axis parser.
        input_c.remote(mask, axes, clock())
        if index in keyboard_events:
            original.handle_keyboard_button(keyboard_events[index])
            input_c.keyboard(keyboard_events[index])
        data = np.zeros((1, 141))
        data[0, 3:7] = [1, *rng.normal(0, 0.01, 3)]
        data[0, 3:7] /= np.linalg.norm(data[0, 3:7])
        data[0, 7:36] = np.array(cfg["DEFAULT_DOF_ANGLES"]) + rng.normal(0, 0.015, 29)
        data[0, 39:42] = rng.normal(0, 0.03, 3)
        data[0, 42:71] = rng.normal(0, 0.1, 29)
        original.state_processor = SimpleNamespace(robot_state_data=data.copy())
        original.policy_action()  # Archived full original IK->policy->q send.
        target_c, _ = current.candidate(data.copy(), collision_check=False)
        values_a = dict(
            observation=original.obs_buf_dict["actor_obs"][:, -115:].copy(),
            history=original.obs_buf_dict["actor_obs"].copy(),
            model_input=captured_a["model_input"],
            raw_action=captured_a["raw_action"],
            clipped_action=original.last_policy_action.copy(),
            scaled_action=original.last_policy_action.copy() * 0.25,
            residual_action=captured_a["residual_action"],
            ik_reference=original.ref_upper_dof_pos.copy(),
            unclipped_target=captured_a["residual_action"]
            + original.default_dof_angles,
            sent_target=captured_a["sent_target"],
            kp=np.array(cfg["MOTOR_KP"]),
            kd=np.array(cfg["MOTOR_KD"]),
        )
        values_c = dict(
            observation=current.obs_buf_dict["actor_obs"][:, -115:].copy(),
            history=current.obs_buf_dict["actor_obs"].copy(),
            model_input=current.last_input.copy(),
            raw_action=current.last_raw.copy(),
            clipped_action=current.last_policy_action.copy(),
            scaled_action=current.last_policy_action.copy() * 0.25,
            residual_action=captured_c["residual_action"],
            ik_reference=current.ref_upper_dof_pos.copy(),
            unclipped_target=target_c.reshape(1, 29),
            sent_target=np.clip(
                target_c,
                cfg["motor_pos_lower_limit_list"],
                cfg["motor_pos_upper_limit_list"],
            ),
            kp=np.array(current.config["MOTOR_KP"]),
            kd=np.array(current.config["MOTOR_KD"]),
        )
        for name in values_a:
            arrays["A_" + name].append(values_a[name])
            arrays["C_" + name].append(values_c[name])
        arrays["state"].append(data)
        controls.append(
            dict(cycle=index, keys=mask, axes=axes, keyboard=keyboard_events.get(index))
        )

    arrays = {key: np.asarray(value) for key, value in arrays.items()}
    differences = {}
    for name in values_a:
        old, new = arrays["A_" + name], arrays["C_" + name]
        differences[name] = dict(
            bit_exact=np.array_equal(old, new), max_abs=float(np.max(np.abs(old - new)))
        )
    end_digest = code_digest()
    report = dict(
        scope="Independent archived-A source normal path, real original IK in distinct namespace, independent actual archived-model ONNX session; matched CPU single-thread ORT configuration. No SDK/network initialized.",
        cycles=72,
        seed=20261125,
        current_source_start_sha256=start_digest,
        current_source_end_sha256=end_digest,
        source_unchanged_during_test=start_digest == end_digest,
        normal_class_method_ast=ast_evidence,
        archived_expectation_source_sha256={
            rel: hashlib.sha256((ORIGINAL_MODEL if rel.startswith("models/") else A / rel).read_bytes()).hexdigest()
            for rel in [
                "rl_policy/base_policy.py",
                "rl_policy/dec_loco/dec_loco.py",
                "rl_policy/loco_manip/loco_manip.py",
                "utils/robot.py",
                "utils/math.py",
                "utils/arm_ik/robot_arm_ik.py",
                "utils/arm_ik/robot_arm_ik_g1_23dof.py",
                "utils/arm_ik/weighted_moving_filter.py",
                "models/falcon/g1_29dof.onnx",
            ]
        },
        controls=controls,
        comparisons=differences,
        excluded_intentional_differences=[
            "fixed-start501-sample10s initialization",
            "normalpause active stance instead of gain-zero",
            "input time/neutral/stop priority validation",
            "postsolve collision/reachability validation",
            "transactional rejected-send behavior",
            "explicit IK failure instead of silent zero fallback",
        ],
        scaled_action_observability="Pre-residual scaled action is reconstructed from each side's independently computed clipped action using the AST-verified original factor .25; residual result itself is observed from each original rl_inference return.",
        pd_comparison_scope="Configured numerical MOTOR_KP/MOTOR_KD contract only; this test does not initialize HG messages or certify SDK wire float32/CRC/mode. Protocol integration is separate.",
    )
    np.savez_compressed(evidence_dir / "independent-a-c-equivalence.npz", **arrays)
    (evidence_dir / "independent-a-c-equivalence.json").write_text(
        json.dumps(report, ensure_ascii=False, indent=2) + "\n"
    )
    assert start_digest == end_digest, (
        "runtime source changed while this test was running"
    )
    assert all(r["bit_exact"] for r in differences.values()), differences


@pytest.mark.parametrize(
    "permuted", [False, True], ids=["g1-identity29", "nonidentity29"]
)
def test_real_legacy_helper_29_distinct_motor_slot_values_without_sdk_init(permuted):
    """Exercise the actual helper, bypassing its network-aware constructor.

    The nonidentity case is a mapping property test; C's validated G1 adapter
    still only accepts its preserved identity mapping, not arbitrary robots.
    """
    from sim2real.utils.comm.command_sender.unitree.unitree_command_sender import (
        UnitreeCommandSender,
    )

    joint_to_motor = (np.arange(29) * 11 + 7) % 29 if permuted else np.arange(29)
    motor_to_joint = np.argsort(joint_to_motor)
    kp = 100.0 + np.arange(29) * 3
    kd = 1.0 + np.arange(29) * 0.125
    sender = UnitreeCommandSender.__new__(UnitreeCommandSender)
    sender.robot = SimpleNamespace(
        NUM_MOTORS=29,
        JOINT2MOTOR=joint_to_motor.tolist(),
        MOTOR2JOINT=motor_to_joint.tolist(),
        DEFAULT_MOTOR_ANGLES=np.linspace(-0.3, 0.3, 29),
        MOTOR_KP=kp,
        MOTOR_KD=kd,
    )
    sender.no_action = 0
    sender.kp_level = sender.kd_level = 1.0
    q = np.linspace(-1.0, 1.0, 29)
    dq = np.arange(29) + 0.125
    tau = np.arange(29) * 2.0 + 0.5
    slots = [SimpleNamespace() for _ in range(29)]
    sender._fill_motor_commands(slots, q, dq, tau)
    for joint, motor in enumerate(joint_to_motor):
        actual = slots[motor]
        assert actual.q == q[joint]
        assert actual.dq == dq[joint]
        assert actual.tau == tau[joint]
        assert actual.kp == kp[motor]
        assert actual.kd == kd[motor]
    assert len({slot.q for slot in slots}) == 29
    assert len({slot.dq for slot in slots}) == 29
    assert len({slot.tau for slot in slots}) == 29
