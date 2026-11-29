"""Bounded upper-level commands: only Engine events and original policy references.

This module cannot construct an SDK message or send to a transport. All targets
still pass the original IK, trained observation contract and Engine final gate.
The "stand" boolean is the original command_stand observation: True/1 enables
commanded locomotion (R2 semantics); False/0 requests zero-velocity stance (L2).
"""

from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Command:
    kind: str
    value: object = None
    received_at: float = 0.0
    valid_until: float = 0.0

    @classmethod
    def create(cls, kind, value=None, *, lifetime=0.06, clock=time.monotonic):
        if not math.isfinite(lifetime) or not 0 < lifetime <= 0.06:
            raise ValueError("command lifetime must be within 60 ms")
        now = clock()
        # Freeze mutable values into numerical tuples before crossing a boundary.
        if isinstance(value, (list, tuple, np.ndarray)):
            value = tuple(value)
        result = cls(kind, value, now, now + lifetime)
        result.validate(now)
        return result

    def validate(self, now):
        if (
            not math.isfinite(self.received_at)
            or not math.isfinite(self.valid_until)
            or not self.received_at <= now < self.valid_until
            or not 0 < self.valid_until - self.received_at <= 0.060000001
        ):
            raise ValueError("external command expired or invalid")
        if self.kind in ("initialize", "policy", "pause", "shutdown"):
            if self.value is not None:
                raise ValueError("event command takes no value")
        elif self.kind == "stand":
            if type(self.value) is not bool:
                raise ValueError("stand requires bool")
        elif self.kind == "velocity":
            self._vector(3, 1.0)
        elif self.kind == "height":
            if (
                type(self.value) not in (int, float)
                or not math.isfinite(self.value)
                or not 0.5 <= self.value <= 0.75
            ):
                raise ValueError("height outside verified training range")
        elif self.kind == "waist":
            a = self._vector(3, 1.0)
            if np.any(abs(a[1:]) > 1e-12):
                raise ValueError("waist roll/pitch require offline diagnostic")
        elif self.kind == "hand_delta":
            self._vector(3, 0.05)
        else:
            raise ValueError("unknown external command")
        return True

    def _vector(self, n, limit):
        a = np.asarray(self.value)
        if (
            a.dtype.kind not in "fiu"
            or a.shape != (n,)
            or not np.isfinite(a).all()
            or np.max(abs(a)) > limit
        ):
            raise ValueError("command vector outside supported range")
        return a.astype(float)


def apply_command(engine, command, *, now=None):
    now = engine.clock() if now is None else now
    command.validate(now)
    if engine.closed or engine.phase in ("FAULT", "SHUTDOWN"):
        raise PermissionError("control session is latched closed or faulted")
    p = engine.core
    if command.kind in ("initialize", "policy", "pause", "shutdown"):
        p.events.append(command.kind)
    elif command.kind == "stand":
        p.stand_command[:] = int(command.value)
        if not command.value:
            p.lin_vel_command[:] = 0
            p.ang_vel_command[:] = 0
    elif command.kind == "velocity":
        a = command._vector(3, 1.0)
        p.lin_vel_command[0] = a[:2] * p.stand_command[0, 0]
        p.ang_vel_command[0, 0] = a[2] * p.stand_command[0, 0]
    elif command.kind == "height":
        p.base_height_command[0, 0] = command.value
    elif command.kind == "waist":
        p.waist_dofs_command[0] = command.value
    elif command.kind == "hand_delta":
        # Same symmetric translation as the original R1/X remote handlers.
        x, y, z = command.value
        p.EE_left_x += x
        p.EE_right_x += x
        p.EE_left_y += y
        p.EE_right_y -= y
        p.EE_left_z += z
        p.EE_right_z += z
        p.update_waypoints()


class CommandChannel:
    """Thread-safe latest semantic commands for an embedding upper-level program.

    One value per command kind, no DDS packets, maximum eight pending kinds and
    a 60 ms deadman after the first submission. Only run_session drains values
    on the policy thread; producers never mutate Policy or invoke SDK methods.
    """

    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.lock = threading.Lock()
        self.pending = {}
        self.last_received = None
        self.revoked = False

    def submit(self, command):
        command.validate(self.clock())
        with self.lock:
            if self.revoked:
                raise PermissionError("external command channel is revoked")
            if (
                self.last_received is not None
                and command.received_at < self.last_received
            ):
                self.revoked = True
                raise ValueError("external command time regressed")
            if len(self.pending) >= 8 and command.kind not in self.pending:
                self.revoked = True
                raise OverflowError("external command channel capacity exceeded")
            self.pending[command.kind] = command
            self.last_received = command.received_at

    def drain(self):
        now = self.clock()
        with self.lock:
            if self.revoked or (
                self.last_received is not None and now - self.last_received > 0.06
            ):
                self.revoked = True
                raise PermissionError("external command deadman expired or revoked")
            values = tuple(self.pending.values())
            self.pending.clear()
        for command in values:
            try:
                command.validate(now)
            except Exception:
                self.revoke()
                raise
        return values

    def revoke(self):
        with self.lock:
            self.revoked = True
            self.pending.clear()
