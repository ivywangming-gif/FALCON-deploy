"""Shared deployment lifecycle around the original FALCON policy and input methods.

No per-inference IPC or changes to the trained normal policy mathematics.
Candidate policy/IK/history and trajectory progress commit only after acceptance.
"""

from __future__ import annotations

from collections import deque
import copy
import logging
import math
import time
from types import SimpleNamespace

import numpy as np
import onnxruntime as ort

from sim2real.rl_policy.loco_manip.loco_manip import LocoManipPolicy
from .state import StateReceiver, Watchdog


class OfflinePolicy(LocoManipPolicy):
    """Reuse original observations, residuals, IK setup and complete input handlers."""

    def __init__(self, config, *, original_ik=True):
        self.config = copy.deepcopy(config)
        self.logger = logging.getLogger("falcon.offline")
        self.events = []
        self.command_sender = SimpleNamespace(kp_level=1.0, no_action=0)
        self.sdk_type = "unitree"
        self._init_robot_config()
        self.num_lower_dofs = self.num_dofs - self.num_upper_dofs
        self._init_obs_config()
        self._init_command_components()
        self.last_policy_action = np.zeros((1, 29))
        self.scaled_policy_action = np.zeros((1, 29))
        self.policy_action_scale = 0.25
        self.residual_upper_body_action = True
        self.phase = 0.0
        self.wc_key_map = {
            1: "R1",
            2: "L1",
            3: "L1+R1",
            4: "start",
            8: "select",
            10: "L1+select",
            16: "R2",
            32: "L2",
            64: "F1",
            128: "F2",
            256: "A",
            512: "B",
            768: "A+B",
            1024: "X",
            1280: "A+X",
            1536: "B+X",
            2048: "Y",
            2304: "A+Y",
            2560: "B+Y",
            3072: "X+Y",
            4096: "up",
            4097: "R1+up",
            4352: "A+up",
            4608: "B+up",
            5120: "X+up",
            6144: "Y+up",
            4104: "select+up",
            8192: "right",
            8193: "R1+right",
            8200: "select+right",
            8448: "A+right",
            8704: "B+right",
            9216: "X+right",
            10240: "Y+right",
            16384: "down",
            16385: "R1+down",
            16392: "select+down",
            16640: "A+down",
            16896: "B+down",
            17408: "X+down",
            18432: "Y+down",
            32768: "left",
            32769: "R1+left",
            32776: "select+left",
            33024: "A+left",
            33280: "B+left",
            33792: "X+left",
            34816: "Y+left",
        }
        options = ort.SessionOptions()
        options.intra_op_num_threads = options.inter_op_num_threads = 1
        # Same bytes were checked by config.load_config before native initialization.
        from .config import MODEL_SHA256
        import hashlib
        from pathlib import Path

        model = Path(config["model_path"]).read_bytes()
        if hashlib.sha256(model).hexdigest() != MODEL_SHA256:
            raise ValueError("ONNX changed before load")
        self.session = ort.InferenceSession(
            model, sess_options=options, providers=["CPUExecutionProvider"]
        )
        i, o = self.session.get_inputs(), self.session.get_outputs()
        if len(i) != 1 or (i[0].name, i[0].shape, i[0].type) != (
            "actor_obs",
            [1, 575],
            "tensor(float)",
        ):
            raise ValueError("model input mismatch")
        if len(o) != 1 or (o[0].name, o[0].shape, o[0].type) != (
            "action",
            [1, 29],
            "tensor(float)",
        ):
            raise ValueError("model output mismatch")
        self.last_raw = None
        self.last_input = None
        self.policy = self._infer
        self._infer({"actor_obs": np.zeros((1, 575), np.float32)})
        self.upper_body_controller = None
        if original_ik:
            self.init_upper_body_controller()  # unmodified original target/interpolation setup
            # Warm native libraries once, then restore ALL original numerical state.
            state = self.transaction_state()
            data = np.zeros((1, 141))
            data[0, 3] = 1
            data[0, 7:36] = self.default_dof_angles
            self.candidate(data)
            self.restore(state)

    def _infer(self, obs):
        value = obs["actor_obs"]
        if (
            value.shape != (1, 575)
            or value.dtype != np.float32
            or not np.isfinite(value).all()
        ):
            raise ValueError("invalid model input")
        self.last_input = value.copy()
        infer_start = time.perf_counter()
        try:
            result = self.session.run(["action"], {"actor_obs": value})[0]
        finally:
            self.last_onnx_s = time.perf_counter() - infer_start
        if (
            result.shape != (1, 29)
            or result.dtype != np.float32
            or not np.isfinite(result).all()
        ):
            raise ValueError("invalid model output")
        self.last_raw = result.copy()
        return result

    def _handle_start_policy(self):
        self.events.append("policy")

    def _handle_init_state(self):
        self.events.append("initialize")

    def _handle_stop_policy(self):
        self.events.append("pause")

    def _handle_kp_control(self, keycode):
        raise ValueError("online gain change is not approved")

    def _handle_joystick_kp_control(self, keycode):
        raise ValueError("online gain change is not approved")

    def _print_control_status(self):
        pass  # remove original console I/O from the periodic input path

    def transaction_state(self):
        result = dict(
            obs={k: v.copy() for k, v in self.obs_buf_dict.items()},
            action=self.last_policy_action.copy(),
            ref=self.ref_upper_dof_pos.copy(),
            phase=self.phase,
            raw=None if self.last_raw is None else self.last_raw.copy(),
            model_input=None if self.last_input is None else self.last_input.copy(),
            phase_time=self.phase_time.copy(),
        )
        solver = self.upper_body_controller
        if solver:
            result["ik"] = {
                name: np.array(getattr(solver, name), copy=True)
                for name in ("init_data", "current_L_tf", "current_R_tf")
            }
            result["orientation"] = {
                name: getattr(solver, name).coeffs().copy()
                for name in ("current_L_orientation", "current_R_orientation")
            }
            result["filter"] = copy.deepcopy(solver.smooth_filter.__dict__)
        return result

    def restore(self, state):
        self.obs_buf_dict = state["obs"]
        self.last_policy_action = state["action"]
        self.ref_upper_dof_pos = state["ref"]
        self.phase = state["phase"]
        self.last_raw = state["raw"]
        self.last_input = state["model_input"]
        self.phase_time = state["phase_time"]
        if "ik" in state:
            import pinocchio as pin

            for name, value in state["ik"].items():
                setattr(self.upper_body_controller, name, value)
            for name, value in state["orientation"].items():
                setattr(self.upper_body_controller, name, pin.Quaternion(value))
            self.upper_body_controller.smooth_filter.__dict__ = state["filter"]

    def candidate(self, state, *, collision_check=True):
        started = time.perf_counter()
        solver = self.upper_body_controller
        timing = {}
        if solver:
            q, tau = solver.get_q_tau(
                self.waypoints_left[0],
                self.waypoints_right[0],
                self.EE_efrc_L,
                self.EE_efrc_R,
            )
            timing["ik_s"] = time.perf_counter() - started
            q, tau = np.asarray(q), np.asarray(tau)
            if (
                q.shape != (8,)
                or not np.isfinite(q).all()
                or not np.isfinite(tau).all()
            ):
                raise ValueError("invalid IK reference")
            t = time.perf_counter()
            if collision_check and solver.check_self_collision(q):
                raise ValueError("IK collision")
            timing["collision_s"] = time.perf_counter() - t
            # Preserve original interpolation and objective; reject invalid reachability.
            t = time.perf_counter()
            import pinocchio as pin

            # Compare to THIS original alpha=.02 interpolated goal. Comparing to
            # the final waypoint incorrectly rejects ordinary .05m hand updates.
            left = pin.SE3(
                solver.current_L_orientation.toRotationMatrix(), solver.current_L_tf
            )
            right = pin.SE3(
                solver.current_R_orientation.toRotationMatrix(), solver.current_R_tf
            )
            error = solver.get_target_waypoint_error(q, left, right)
            if not math.isfinite(error) or error > 0.05:
                raise ValueError("unreachable hand reference (TEST ONLY residual)")
            timing["reachability_s"] = time.perf_counter() - t
            self.ref_upper_dof_pos[0, [0, 1, 2, 3, 7, 8, 9, 10]] = q
            self.ref_upper_dof_pos[0, [4, 5, 6, 11, 12, 13]] = 0.0
        t = time.perf_counter()
        scaled = self.rl_inference(
            state
        )  # ORIGINAL observation/history/clip/residual methods
        timing["observation_and_onnx_s"] = time.perf_counter() - t
        timing["onnx_s"] = self.last_onnx_s
        timing["observation_and_action_postprocess_s"] = max(
            0.0, timing["observation_and_onnx_s"] - self.last_onnx_s
        )
        target = scaled + self.default_dof_angles
        return target[0], timing


class Input:
    """Original controls via original handlers; fresh edges and stop priority added."""

    def __init__(self, policy, clock=time.monotonic):
        self.policy = policy
        self.clock = clock
        self.armed = False
        self.previous = 0
        self.last_received = None
        self.lost = False
        self.recovery_pending = False
        self.rearm_at = None

    def lose_remote(self):
        if not self.lost:
            self.policy.events.append("input_lost")
        self.lost = True
        self.armed = False
        self.recovery_pending = False
        self.rearm_at = None
        self.previous = 0
        self.policy.stand_command[:] = 0
        self.policy.lin_vel_command[:] = 0
        self.policy.ang_vel_command[:] = 0

    def keyboard(self, key):
        if key == "Escape":
            self.policy.events.append("shutdown")
        else:
            self.policy.handle_keyboard_button(key)

    def remote(self, keys, axes, received_at):
        if (
            not math.isfinite(received_at)
            or received_at < 0
            or received_at > self.clock() + 1e-9
        ):
            raise ValueError("invalid remote receive time")
        if self.last_received is not None:
            if received_at < self.last_received:
                raise ValueError("remote receive time regressed")
            if received_at == self.last_received:
                return
            if received_at - self.last_received > 0.06:
                self.lose_remote()
        raw_axes = np.asarray(axes)
        if raw_axes.dtype.kind not in "fiu":
            raise ValueError("remote axes must be real numeric values")
        a = raw_axes.astype(float)
        if (
            type(keys) is not int
            or not 0 <= keys < 65536
            or a.shape != (3,)
            or not np.isfinite(a).all()
            or np.max(abs(a)) > 1
        ):
            raise ValueError("invalid remote input")
        self.last_received = received_at
        self.rearm_at = None
        if self.lost:
            neutral = bool(np.max(abs(a)) <= 0.1)
            if keys == 0 and neutral:
                self.recovery_pending = True
            elif (
                keys == 4 and self.previous == 0 and neutral
                and self.recovery_pending
            ):
                self.policy.events.append("remote_rearm")
                self.rearm_at = received_at
                self.recovery_pending = False
            else:
                self.recovery_pending = False
            self.previous = keys
            return
        if not self.armed:
            if keys == 0 and np.max(abs(a)) <= 0.1:
                self.armed = True
            self.previous = keys
            return
        if keys & 2560 == 2560:
            if self.previous & 2560 != 2560:
                self.policy._handle_stop_policy()
        elif keys != self.previous and keys:
            name = self.policy.wc_key_map.get(keys)
            if name:
                self.policy.handle_joystick_button(name)
        if keys == 0:
            lx, ly, rx = a
            self.policy.lin_vel_command[0] = [
                ly if abs(ly) > 0.1 else 0,
                -lx if abs(lx) > 0.1 else 0,
            ]
            self.policy.lin_vel_command *= self.policy.stand_command[0, 0]
            self.policy.ang_vel_command[0, 0] = (
                -rx if abs(rx) > 0.1 else 0
            ) * self.policy.stand_command[0, 0]
        self.previous = keys


class MemoryRobot:
    mode = "offline"

    def __init__(self, config, clock=time.monotonic):
        self.config = config
        self.clock = clock
        self.receiver = StateReceiver(config, clock)
        self.q = np.array(config["DEFAULT_DOF_ANGLES"])
        self.tick = 0
        self.total_sent = 0
        self.last_accepted_target = None
        self.fail_send = False
        self.delay = 0.0
        self.control_confirmed = True
        self.closed = False

    def update(self):
        data = np.zeros((1, 141))
        data[0, 3] = 1
        data[0, 7:36] = self.q
        self.tick = (self.tick + 20) % 2**32
        return self.receiver.ingest(data, tick=self.tick, mode_machine=5)

    def send(self, target, snapshot):
        if self.closed or self.fail_send:
            return False
        if self.delay:
            time.sleep(self.delay)
        self.q = np.asarray(target).copy()
        self.last_accepted_target = self.q.copy()
        self.total_sent += 1
        return True

    def close(self):
        self.closed = True
        self.receiver.close()


class Engine:
    """One policy/transaction core; real authority requires independent admission."""

    def __init__(
        self,
        config,
        robot,
        *,
        original_ik=True,
        clock=time.monotonic,
        logger=None,
        collision_check=True,
        init_shape="linear",
        rate_study=None,
        integrity=None,
        cancelled=None,
        permit=None,
    ):
        self.real_mode = robot.mode == "real"
        if robot.mode not in ("offline", "sim", "loopback-dds", "replay", "real"):
            raise RuntimeError("unsupported motion mode")
        self.permit = permit
        if self.real_mode:
            from sim2real.admission import require_permit

            require_permit(permit, scope="motion")
            if not callable(getattr(robot, "send_before", None)):
                raise PermissionError(
                    "real transport must preserve the complete-cycle send deadline"
                )
            if (
                not original_ik
                or not collision_check
                or init_shape != "linear"
                or rate_study is not None
            ):
                raise PermissionError(
                    "real deployment requires original IK and normal safety configuration"
                )
        self.config = copy.deepcopy(config)
        self.robot = robot
        self.clock = clock
        self.logger = logger
        self.core = OfflinePolicy(config, original_ik=original_ik)
        self.input = Input(self.core, clock)
        self.phase = "WAITING"
        self.reason = ""
        self.last_record = None
        self.last_timing = {}
        self.last_target = None
        # A sampling skip may consume the policy event before the first ACTIVE
        # command. Keep its takeover check pending until that command commits.
        self.takeover_pending = False
        self.takeover_origin = None
        self.takeover_steps = 0
        self.init_start = None
        self.init_count = 0
        self.history_commits = 0
        self.closed = False
        self.last_cycle_time = None
        self.period_misses = 0
        self.collision_check = collision_check
        self.init_shape = init_shape
        self.rate_study = rate_study
        self.integrity = integrity
        # Read the supervisor's shared revocation flag directly. It must not
        # wait for another outer-loop iteration or a queued input event.
        self.cancelled = cancelled if cancelled is not None else lambda: False
        self.watchdog = Watchdog(
            started_at=clock(),
            first_timeout=0.5,
            max_age=0.06,
            expected_mode=self.config["UNITREE_LEGGED_CONST"]["MODE_MACHINE"],
            max_source_gap=0.06,
        )
        self.ring = deque(maxlen=128)
        self.kp = np.array(config["MOTOR_KP"])
        self.kd = np.array(config["MOTOR_KD"])
        self.lo = np.array(config["motor_pos_lower_limit_list"])
        self.hi = np.array(config["motor_pos_upper_limit_list"])

    def record(self, record):
        self.last_record = record
        self.ring.append(record)
        if self.logger and not self.logger.record(record):
            self.phase = "FAULT"
            self.reason = "log unavailable"
            # A failed sink cannot record its own failure. Preserve evidence in
            # memory without retrying recursively or denying an accepted packet.
            failure = dict(
                kind="fault",
                reason=self.reason,
                time=self.clock(),
                sent=self.robot.total_sent,
                history_commits=self.history_commits,
            )
            self.ring.append(failure)
            self.last_record = failure

    def physical_check(self, snapshot):
        data = snapshot.data
        q, dq = data[0, 7:36], data[0, 42:71]
        if (
            (q < self.lo - 0.1).any()
            or (q > self.hi + 0.1).any()
            or (abs(dq) > self.config["motor_vel_limit_list"]).any()
        ):
            raise ValueError("state physical bounds")
        if 1 - 2 * np.sum(data[0, 4:6] ** 2) < math.cos(0.8):
            raise ValueError("body tilt (TEST ONLY)")

    def integrity_check(self):
        if self.integrity is not None:
            problem = self.integrity.check()
            if problem:
                raise RuntimeError("integrity: " + str(problem))

    def cancellation_check(self):
        # Predicate errors propagate to the same latched fail-closed path.
        if self.cancelled():
            raise PermissionError("supervisor stop requested; send authority revoked")
        if self.real_mode:
            from sim2real.admission import require_permit

            require_permit(self.permit, scope="motion")

    def fault(self, reason, *, timing=None):
        self.phase = "FAULT"
        self.reason = str(reason)
        revoke = getattr(self.robot, "revoke", None)
        if callable(revoke):
            try:
                revoke(self.reason)
            except Exception as exc:
                self.reason += "; transport revocation failed: " + str(exc)
        if self.real_mode:
            self.permit.revoke(self.reason)
        self.record(
            dict(
                kind="fault",
                reason=self.reason,
                time=self.clock(),
                sent=self.robot.total_sent,
                timing=timing,
            )
        )

    def authorize_offline(self):
        if self.real_mode:
            raise PermissionError("offline authorization cannot grant robot motion")
        snapshot = self.robot.receiver.snapshot()
        if self.phase == "WAITING" and snapshot is not None and snapshot.valid:
            self.phase = "HOLD"

    def authorize_reviewed(self):
        if not self.real_mode:
            raise PermissionError(
                "reviewed authorization applies only to real deployment"
            )
        self.cancellation_check()
        snapshot = self.robot.receiver.snapshot()
        problem = self.watchdog.check(snapshot, self.clock())
        if (
            problem
            or snapshot is None
            or not snapshot.valid
            or not self.robot.control_confirmed
        ):
            raise PermissionError(
                problem or "fresh state and confirmed ownership required"
            )
        self.physical_check(snapshot)
        if self.phase == "WAITING":
            self.phase = "HOLD"

    def cycle(
        self,
        *,
        budget=True,
        diagnostic_untrained=False,
        started_at=None,
        sampling_guard=None,
    ):
        start = time.perf_counter() if started_at is None else started_at
        now = self.clock()
        period = None if self.last_cycle_time is None else now - self.last_cycle_time
        self.last_cycle_time = now
        timing = {}
        takeover_delta = None
        self.last_timing = timing
        before = None
        if self.closed or self.phase in ("FAULT", "SHUTDOWN"):
            return None
        try:
            self.cancellation_check()
            if self.real_mode and (
                not budget or diagnostic_untrained or sampling_guard is False
            ):
                raise PermissionError(
                    "real deployment cannot disable timing/training gates"
                )
            if not math.isfinite(start) or start < 0 or start > time.perf_counter():
                raise ValueError("invalid complete-cycle start time")
            if budget and time.perf_counter() - start >= 0.02:
                raise TimeoutError("complete-cycle budget exhausted before inference")
            self.integrity_check()
            if self.logger and not self.logger.healthy():
                raise RuntimeError("logger failed")
            t = time.perf_counter()
            snapshot = self.robot.receiver.snapshot()
            timing["state_read_s"] = time.perf_counter() - t
            # Native reception can progress while snapshot() copies its frame.
            # Compare against a clock sampled after that read, not cycle entry;
            # otherwise a valid concurrently received frame appears "future".
            # Sampling period/budget still use the original cycle start above.
            now = self.clock()
            problem = self.watchdog.check(snapshot, now)
            if problem:
                raise ValueError(problem)
            if snapshot is None:
                return None
            if not self.robot.control_confirmed:
                raise ValueError("control ownership lost")
            if (
                self.input.last_received is not None
                and now - self.input.last_received > 0.06
            ):
                if not self.input.lost:
                    self.input.lose_remote()
            events = self.core.events
            self.core.events = []
            self.record(
                dict(
                    kind="input",
                    time=now,
                    events=events,
                    state=snapshot.data.tolist(),
                    sequence=snapshot.sequence,
                    tick=snapshot.tick,
                    received_at=snapshot.received_at,
                )
            )
            if self.phase == "FAULT":
                raise RuntimeError("input log unavailable")
            if "shutdown" in events:
                self.phase = "SHUTDOWN"
                return None
            if self.input.lost:
                if self.phase != "ACTIVE" or self.takeover_pending:
                    raise TimeoutError("remote disconnected outside established policy control")
                # Remote silence alone requests the existing pause path. Every
                # state/IK/ownership/deadline/SDK gate below still applies.
                self.core.stand_command[:] = 0
                self.core.lin_vel_command[:] = 0
                self.core.ang_vel_command[:] = 0
                if "input_lost" in events:
                    self.record(dict(kind="remote_lost", time=now, sent=self.robot.total_sent))
                elif (
                    "remote_rearm" in events
                    and self.input.rearm_at == self.input.last_received
                    and self.input.rearm_at is not None
                    and self.input.last_received is not None
                    and now - self.input.last_received <= 0.06
                ):
                    self.input.lost = False
                    self.input.armed = True
                    self.input.recovery_pending = False
                    self.record(dict(kind="remote_rearmed", time=now, sent=self.robot.total_sent))
                # No queued keyboard/channel/script event may resume movement
                # in the loss or reauthorization cycle. Shutdown was handled above.
                events = ["pause"]
            if "pause" in events:
                self.core.stand_command[:] = 0
                self.core.lin_vel_command[:] = 0
                self.core.ang_vel_command[:] = 0
                if self.phase in ("INITIALIZING", "READY"):
                    self.phase = "HOLD"
            elif "initialize" in events and self.phase == "HOLD":
                self.init_start = snapshot.data[0, 7:36].copy()
                if np.max(abs(self.init_start - self.core.default_dof_angles)) > 0.5:
                    raise ValueError("initial pose outside TEST ONLY start envelope")
                self.init_count = 0
                self.phase = "INITIALIZING"
            elif "policy" in events and self.phase == "READY":
                self.phase = "ACTIVE"
                self.takeover_pending = True
                self.takeover_origin = (
                    snapshot.data[0, 7:36].copy()
                    if self.last_target is None else self.last_target.copy()
                )
                self.takeover_steps = 0
            if self.phase == "WAITING":
                return None
            if period is not None and (not math.isfinite(period) or period < 0):
                raise ValueError("invalid sampling clock")
            if (
                (budget if sampling_guard is None else sampling_guard)
                and period is not None
                and period > 0.025
            ):
                self.period_misses += 1
                self.record(
                    dict(
                        kind="period_miss",
                        time=now,
                        period_s=period,
                        count=self.period_misses,
                    )
                )
                if self.period_misses >= 3:
                    raise TimeoutError(
                        "consecutive sampling intervals exceeded 25ms TEST ONLY tolerance"
                    )
                return None
            self.period_misses = 0
            if not diagnostic_untrained:
                h = float(self.core.base_height_command[0, 0])
                w = self.core.waist_dofs_command[0]
                if (
                    not 0.5 <= h <= 0.75 + 1e-8
                    or not -1 <= w[0] <= 1
                    or np.any(abs(w[1:]) > 1e-12)
                ):
                    raise ValueError(
                        "command outside verified training range; offline diagnostic required"
                    )
            if (
                np.max(abs(self.core.lin_vel_command)) > 1
                or np.max(abs(self.core.ang_vel_command)) > 1
            ):
                raise ValueError("velocity outside training range")
            if self.core.command_sender.kp_level != 1:
                raise ValueError("gain modification rejected")
            data = snapshot.data
            q = data[0, 7:36]
            dq = data[0, 42:71]
            self.physical_check(snapshot)
            if self.takeover_pending and self.takeover_steps >= 50:
                raise TimeoutError("policy takeover did not converge within 50 accepted cycles")
            t = time.perf_counter()
            before = self.core.transaction_state()
            timing["policy_snapshot_s"] = time.perf_counter() - t
            target, parts = self.core.candidate(
                data, collision_check=self.collision_check
            )
            timing.update(parts)
            # The control thread exclusively owns policy state. Keep the live
            # candidate until Write is accepted; any rejection below restores
            # the one pre-cycle snapshot in the exception handler. Copying the
            # candidate and restoring both versions adds no rejection coverage.
            if self.phase == "INITIALIZING":
                # Samples 0..500 span exactly 500 periods (10s at 50Hz).
                alpha = min(self.init_count, 500) / 500.0
                if self.init_shape == "smoothstep":
                    alpha = alpha * alpha * (3 - 2 * alpha)
                target = (
                    self.init_start
                    + (self.core.default_dof_angles - self.init_start) * alpha
                )
            elif self.phase in ("HOLD", "READY"):
                target = (
                    self.last_target.copy()
                    if self.last_target is not None
                    else q.copy()
                )
            if not np.isfinite(target).all():
                raise ValueError("invalid target")
            raw = target.copy()
            target = np.clip(target, self.lo, self.hi)
            takeover_complete = False
            if self.takeover_pending and self.phase == "ACTIVE":
                # Entry only: ramp the live, unchanged policy target over 20
                # accepted periods; allow at most 50 to join it. A slow
                # all-axis ramp destabilized the original policy in MuJoCo;
                # this shorter transient is validated separately from steady
                # algorithm equivalence. Never rate-limit normal balance.
                alpha = min(self.takeover_steps + 1, 20) / 20.0
                alpha = alpha * alpha * (3 - 2 * alpha)
                origin = q if self.takeover_origin is None else self.takeover_origin
                proposed = origin + alpha * (target - origin)
                previous_target = q if self.last_target is None else self.last_target
                policy_target = target
                target = previous_target + np.clip(proposed - previous_target, -0.2, 0.2)
                takeover_complete = alpha == 1 and np.allclose(
                    target, policy_target, rtol=0, atol=1e-8
                )
                takeover_delta = float(np.max(abs(target - previous_target)))
                if (
                    self.real_mode
                    and takeover_delta
                    > self.permit.conditions["takeover_max_delta_rad"]
                ):
                    raise PermissionError(
                        "policy takeover exceeds independently reviewed target delta"
                    )
            if self.rate_study is not None and self.last_target is not None:
                target = self.last_target + np.clip(
                    target - self.last_target,
                    -self.rate_study * 0.02,
                    self.rate_study * 0.02,
                )
            timing["before_send_s"] = time.perf_counter() - start
            if budget and timing["before_send_s"] >= 0.02:
                raise TimeoutError("end-to-end budget before send")
            # Copy/revalidate under the receiver's short lock; never hold it over SDK Write.
            gate_start = time.perf_counter()
            latest = self.robot.receiver.snapshot()
            problem = self.watchdog.check(latest, self.clock())
            if (
                problem
                or latest is None
                or not latest.valid
                or latest.mode_machine != snapshot.mode_machine
            ):
                raise ValueError(problem or "state invalidated")
            if self.logger and not self.logger.healthy():
                raise RuntimeError("logger failed before send")
            self.physical_check(latest)
            self.integrity_check()
            if not self.robot.control_confirmed or self.phase not in (
                "HOLD",
                "INITIALIZING",
                "READY",
                "ACTIVE",
            ):
                raise PermissionError("send permission revoked")
            timing["final_gate_s"] = time.perf_counter() - gate_start
            if budget and time.perf_counter() - start >= 0.02:
                raise TimeoutError("complete-cycle budget expired in final send gate")
            self.cancellation_check()
            t = time.perf_counter()
            send_before = getattr(self.robot, "send_before", None)
            if budget and callable(send_before):
                # Convert remaining duration rather than assume perf_counter and
                # monotonic have the same epoch. Taking the monotonic anchor
                # first makes this conversion conservative, never a renewal.
                monotonic_anchor = time.monotonic()
                remaining = 0.02 - (time.perf_counter() - start)
                if remaining <= 0:
                    raise TimeoutError("complete-cycle budget expired before transport")
                accepted = send_before(target, snapshot, monotonic_anchor + remaining)
            else:
                accepted = self.robot.send(target, snapshot)
            timing["send_s"] = time.perf_counter() - t
            timing["end_to_end_s"] = time.perf_counter() - start
            if accepted is not True:
                raise OSError("SDK send rejected")
            # Transport acceptance ledger is distinct from committed policy progress.
            actual = np.asarray(self.robot.last_accepted_target).copy()
            if (
                actual.shape != (29,)
                or not np.isfinite(actual).all()
                or not np.allclose(
                    actual, np.asarray(target, dtype=np.float32), rtol=0, atol=1e-6
                )
            ):
                self.record(
                    dict(
                        kind="accepted_receipt_fault",
                        time=now,
                        sent=self.robot.total_sent,
                        receipt_shape=list(actual.shape),
                        requested_target=target.tolist(),
                    )
                )
                raise ValueError(
                    "invalid accepted-target receipt; packet may already be accepted"
                )
            try:
                self.cancellation_check()
                if not self.robot.control_confirmed or getattr(
                    self.robot, "revoked", False
                ):
                    raise PermissionError(
                        "transport authority revoked during accepted SDK write"
                    )
            except Exception:
                self.record(
                    dict(
                        kind="accepted_after_revoke",
                        time=now,
                        target=actual.tolist(),
                        timing=timing,
                        sent=self.robot.total_sent,
                    )
                )
                # Keep the accepted packet ledger, but never commit policy/IK/
                # trajectory state. A write already in flight is not recalled.
                raise
            if budget and timing["end_to_end_s"] >= 0.02:
                self.record(
                    dict(
                        kind="late_accept",
                        time=now,
                        target=actual.tolist(),
                        timing=timing,
                        sent=self.robot.total_sent,
                    )
                )
                raise TimeoutError(
                    "SDK completed after 20ms; accepted packet cannot be recalled"
                )
            before = None
            self.last_target = actual
            self.history_commits += 1
            if self.phase == "ACTIVE" and self.takeover_pending:
                self.takeover_steps += 1
                self.takeover_pending = not takeover_complete
            if self.phase == "INITIALIZING":
                self.init_count = min(self.init_count + 1, 501)
                if (
                    self.init_count == 501
                    and np.max(abs(q - self.core.default_dof_angles)) < 0.15
                    and np.max(abs(dq)) < 1
                ):
                    self.phase = "READY"
            record = dict(
                kind="cycle",
                time=now,
                phase=self.phase,
                init_count=self.init_count,
                history_commits=self.history_commits,
                target=target.tolist(),
                raw_target=raw.tolist(),
                raw_action=self.core.last_raw.tolist(),
                input=self.core.last_input.tolist(),
                reference=self.core.ref_upper_dof_pos.tolist(),
                last_policy_action=self.core.last_policy_action.tolist(),
                kp=self.kp.tolist(),
                kd=self.kd.tolist(),
                timing=timing,
                takeover_delta_rad=takeover_delta,
                takeover_pending=self.takeover_pending,
                takeover_steps=self.takeover_steps,
                remote_latched=self.input.lost,
                sent=self.robot.total_sent,
            )
            log_start = time.perf_counter()
            self.record(record)
            timing["record_s"] = time.perf_counter() - log_start
            timing["whole_loop_s"] = time.perf_counter() - start
            return record
        except Exception as exc:
            if before is not None:
                self.core.restore(before)
            timing["failure_elapsed_s"] = time.perf_counter() - start
            self.fault(f"{type(exc).__name__}: {exc}", timing=timing)
            return None

    def close(self):
        if self.closed:
            return
        self.closed = True
        self.phase = "SHUTDOWN"
        try:
            revoke = getattr(self.robot, "revoke", None)
            try:
                if callable(revoke):
                    revoke("engine closed")
            finally:
                self.robot.close()
        finally:
            if self.real_mode:
                self.permit.revoke("engine closed")
            if self.integrity is not None:
                self.integrity.close()
            if self.logger:
                self.logger.close()
