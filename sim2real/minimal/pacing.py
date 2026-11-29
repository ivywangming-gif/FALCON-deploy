"""Absolute pacing without spin or catch-up bursts; platform effects are measured."""

import ctypes
import sys
import time


class Pacer:
    def __init__(self, period=0.02):
        self.period = period
        self.deadline = time.monotonic()
        self.method = "absolute time.sleep"
        self.qos_result = None
        if sys.platform == "darwin":
            # pthread/qos.h QOS_CLASS_USER_INTERACTIVE, only this unprivileged
            # worker thread. No host configuration or privilege change.
            lib = ctypes.CDLL("/usr/lib/libSystem.B.dylib")
            fn = lib.pthread_set_qos_class_self_np
            fn.argtypes = [ctypes.c_uint, ctypes.c_int]
            fn.restype = ctypes.c_int
            self.qos_result = fn(0x21, 0)
            self.method += "; per-thread QoS user-interactive requested"

    def wait(self):
        self.deadline += self.period
        now = time.monotonic()
        skipped = 0
        if self.deadline <= now:
            skipped = int((now - self.deadline) / self.period) + 1
            self.deadline += skipped * self.period
        time.sleep(max(0, self.deadline - time.monotonic()))
        return skipped
