"""Copy-isolated snapshots and monotonic feedback monitoring; no network imports."""

from __future__ import annotations

from dataclasses import dataclass
import math
import threading
import time

import numpy as np


@dataclass(frozen=True)
class StateSnapshot:
    payload: bytes
    received_at: float
    sequence: int
    tick: int | None
    mode_machine: int
    valid: bool
    reason: str = ""
    motor_status: tuple = ()
    temperatures: tuple = ()

    @property
    def data(self):
        # Immutable bytes-backed view: callers cannot re-enable writes.
        return np.frombuffer(self.payload, dtype=np.float64).reshape(1, 141)

    @classmethod
    def create(
        cls,
        data,
        received_at,
        sequence,
        tick=None,
        mode_machine=5,
        motor_status=(),
        temperatures=(),
    ):
        reason = ""
        try:
            original = np.asarray(data)
            if original.dtype.kind not in "fiu":
                raise ValueError("state must be real numeric")
            a = np.array(original, dtype=np.float64, copy=True)
            if (
                a.shape != (1, 141)
                or a.dtype.kind not in "fiu"
                or not np.isfinite(a).all()
            ):
                raise ValueError("state shape/type/non-finite")
            if (
                not math.isfinite(received_at)
                or received_at < 0
                or type(sequence) is not int
                or sequence < 1
            ):
                raise ValueError("invalid receive metadata")
            if tick is not None and (type(tick) is not int or not 0 <= tick < 2**32):
                raise ValueError("invalid source tick")
            if type(mode_machine) is not int or not 0 <= mode_machine <= 255:
                raise ValueError("invalid machine mode")
            norm = np.linalg.norm(a[0, 3:7])
            if abs(norm - 1.0) > 0.01:
                raise ValueError("invalid wxyz quaternion norm")
            if motor_status and (
                len(motor_status) != 29 or any(x != 0 for x in motor_status)
            ):
                raise ValueError("motor health fault")
            if temperatures and (
                len(temperatures) != 29 or not np.isfinite(temperatures).all()
            ):
                raise ValueError("invalid motor temperature")
            payload = a.astype(np.float64).tobytes()
        except (ValueError, TypeError, OverflowError) as exc:
            payload = bytes(141 * 8)
            reason = str(exc)
        return cls(
            payload,
            float(received_at),
            sequence,
            tick,
            mode_machine,
            not reason,
            reason,
            tuple(motor_status),
            tuple(temperatures),
        )


class StateReceiver:
    """The latest callback, including invalid callbacks, replaces the prior frame."""

    def __init__(self, config, clock=time.monotonic):
        self.config = config
        self.clock = clock
        self.lock = threading.Lock()
        self.sequence = 0
        self.latest = None
        self.closed = False

    def ingest(
        self, data, *, tick=None, mode_machine=5, motor_status=(), temperatures=()
    ):
        with self.lock:
            if self.closed:
                return None
            self.sequence += 1
            self.latest = StateSnapshot.create(
                data,
                self.clock(),
                self.sequence,
                tick,
                mode_machine,
                motor_status,
                temperatures,
            )
            return self.latest

    def ingest_hg(self, msg, crc=None):
        try:
            if crc is not None and crc.Crc(msg) != msg.crc:
                raise ValueError("LowState CRC mismatch")
            if len(msg.motor_state) != 35:
                raise ValueError("HG requires 35 motor slots")
            if msg.mode_pr != 0:
                raise ValueError("HG state requires reviewed PR mode")
            if not np.isfinite([[m.q, m.dq, m.tau_est] for m in msg.motor_state]).all():
                raise ValueError("HG state has nonfinite motor fields")
            a = np.zeros((1, 141), np.float64)
            a[0, 3:7] = msg.imu_state.quaternion
            a[0, 39:42] = msg.imu_state.gyroscope
            a[0, 106:109] = msg.imu_state.accelerometer
            statuses = []
            temperatures = []
            for joint, motor in enumerate(self.config["JOINT2MOTOR"]):
                m = msg.motor_state[motor]
                a[0, 7 + joint] = m.q
                a[0, 42 + joint] = m.dq
                a[0, 77 + joint] = m.tau_est
                statuses.append(int(m.motorstate))
                temperatures.append(max(m.temperature))
            return self.ingest(
                a,
                tick=int(msg.tick),
                mode_machine=int(msg.mode_machine),
                motor_status=statuses,
                temperatures=temperatures,
            )
        except Exception as exc:
            result = self.ingest(np.full((1, 141), np.nan))
            # Keep diagnostic reason without preserving an older, apparently valid frame.
            if result is not None:
                with self.lock:
                    from dataclasses import replace

                    self.latest = replace(
                        result, reason=f"HG decode: {type(exc).__name__}: {exc}"
                    )
            return self.snapshot()

    def ingest_native(self, frame):
        """Consume one atomic native HG frame without refreshing its receive time.

        Native local sequence, robot tick and CLOCK_MONOTONIC receive timestamp
        remain separate. Re-reading the same frame never creates fresh feedback.
        An invalid CRC/frame replaces the prior valid snapshot.
        """
        from dataclasses import replace

        with self.lock:
            if self.closed or frame is None:
                return self.latest
            sequence = frame.get("sequence")
            if self.latest is not None and sequence == self.sequence:
                return self.latest
            try:
                if type(sequence) is not int or sequence < 1:
                    raise ValueError("invalid native receive sequence")
                if frame.get("mode_pr") != 0:
                    raise ValueError("HG state requires reviewed PR mode")
                received_at = frame["received_at"]
                data = np.zeros((1, 141), np.float64)
                for name, destination, size in (
                    ("quaternion", slice(3, 7), 4),
                    ("gyroscope", slice(39, 42), 3),
                    ("accelerometer", slice(106, 109), 3),
                ):
                    value = np.asarray(frame[name])
                    if value.shape != (size,) or value.dtype.kind not in "fiu":
                        raise ValueError("invalid native " + name)
                    data[0, destination] = value
                mapping = self.config["JOINT2MOTOR"]
                for name, destination in (
                    ("q", slice(7, 36)),
                    ("dq", slice(42, 71)),
                    ("tau_est", slice(77, 106)),
                ):
                    value = np.asarray(frame[name])
                    if value.shape != (35,) or value.dtype.kind not in "fiu":
                        raise ValueError("HG native " + name + " must have 35 slots")
                    data[0, destination] = value[mapping]
                status, temperature = (
                    frame["motor_status"],
                    np.asarray(frame["temperature"]),
                )
                if len(status) != 35 or temperature.shape not in ((35,), (35, 2)):
                    raise ValueError("HG native health must have 35 slots")
                if temperature.ndim == 2:
                    temperature = temperature.max(axis=1)
                snapshot = StateSnapshot.create(
                    data,
                    received_at,
                    sequence,
                    frame["tick"],
                    frame["mode_machine"],
                    tuple(status[i] for i in mapping),
                    tuple(temperature[i] for i in mapping),
                )
                if frame.get("valid") is not True or frame.get("crc_ok") is not True:
                    snapshot = replace(
                        snapshot,
                        valid=False,
                        reason="native HG: "
                        + str(frame.get("reason") or "invalid CRC/frame"),
                    )
            except (KeyError, ValueError, TypeError, IndexError) as exc:
                sequence = (
                    sequence
                    if type(sequence) is int and sequence > 0
                    else self.sequence + 1
                )
                snapshot = StateSnapshot.create(
                    np.full((1, 141), np.nan), self.clock(), sequence
                )
                snapshot = replace(snapshot, reason="native HG decode: " + str(exc))
            self.sequence, self.latest = sequence, snapshot
            return snapshot

    def snapshot(self):
        with self.lock:
            return self.latest

    def close(self):
        with self.lock:
            self.closed = True


class Watchdog:
    def __init__(
        self,
        *,
        started_at,
        first_timeout,
        max_age,
        expected_mode,
        max_source_gap,
        max_invalid=1,
    ):
        if any(
            not math.isfinite(x) or x <= 0
            for x in (first_timeout, max_age, max_source_gap)
        ):
            raise ValueError("invalid watchdog parameters")
        self.started_at = started_at
        self.first_timeout = first_timeout
        self.max_age = max_age
        self.expected_mode = expected_mode
        self.max_source_gap = max_source_gap
        self.max_invalid = max_invalid
        self.last_sequence = 0
        self.last_tick = None
        self.source_progress = None
        self.invalid_count = 0
        self.last_receive = None
        self.max_receive_gap = 0.0
        self.last_now = started_at

    def check(self, state, now):
        if not math.isfinite(now) or now < self.last_now:
            return "monotonic clock regression"
        self.last_now = now
        if state is None:
            return (
                "first state timeout"
                if now - self.started_at >= self.first_timeout
                else None
            )
        if not state.valid:
            if state.sequence != self.last_sequence:
                self.invalid_count += 1
                self.last_sequence = state.sequence
            return (
                f"invalid state: {state.reason}"
                if self.invalid_count >= self.max_invalid
                else None
            )
        age = now - state.received_at
        if age < 0 or age > self.max_age:
            return "stale or future state"
        if state.mode_machine != self.expected_mode:
            return "unexpected mode_machine"
        if state.sequence < self.last_sequence:
            return "receive sequence regression"
        if state.sequence != self.last_sequence:
            if self.last_receive is not None:
                gap = state.received_at - self.last_receive
                self.max_receive_gap = max(self.max_receive_gap, gap)
                if gap < 0 or gap > self.max_age:
                    return "callback interval exceeded"
            if state.tick is not None and self.last_tick is not None:
                delta = (state.tick - self.last_tick) % 2**32
                if delta >= 2**31:
                    return "source tick out of order or robot restart"
                if delta:
                    self.source_progress = state.received_at
            else:
                self.source_progress = state.received_at
            self.last_tick = state.tick
            self.last_sequence = state.sequence
            self.last_receive = state.received_at
            self.invalid_count = 0
        if (
            self.source_progress is not None
            and now - self.source_progress > self.max_source_gap
        ):
            return "source tick stopped progressing"
        return None
