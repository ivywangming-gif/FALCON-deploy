"""Bounded asynchronous JSONL trace and bounded pre-fault ring."""

from __future__ import annotations

from collections import deque
import copy
import json
import gzip
import datetime
import importlib.metadata
import platform
from pathlib import Path
import queue
import threading
import time


def environment_metadata():
    """Record the actual run environment without importing SDK network modules."""
    dependencies = {}
    for name in (
        "numpy",
        "onnxruntime",
        "mujoco",
        "unitree_sdk2py",
        "cyclonedds",
        "pin",
        "casadi",
    ):
        try:
            dependencies[name] = importlib.metadata.version(name)
        except importlib.metadata.PackageNotFoundError:
            dependencies[name] = None
    return dict(
        started_at_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),
        python=platform.python_version(),
        platform=platform.platform(),
        machine=platform.machine(),
        dependencies=dependencies,
    )


class RuntimeLogger:
    def __init__(
        self,
        path,
        *,
        capacity=256,
        max_bytes=64 * 1024 * 1024,
        ring_size=128,
        opener=open,
    ):
        if capacity <= 0 or max_bytes <= 0 or ring_size <= 0:
            raise ValueError("invalid logger bounds")
        self.path = Path(path)
        self.path.parent.mkdir(exist_ok=True, parents=True)
        self.queue = queue.Queue(capacity)
        self.ring = deque(maxlen=ring_size)
        self.max_bytes = max_bytes
        self.written = 0
        self.serialization_times = deque(maxlen=262144)
        self.write_times = deque(maxlen=262144)
        self.timed_records = 0
        self.error = None
        self.dropped = 0
        self.closed = False
        self.stop = threading.Event()
        self.opener = opener
        self.thread = threading.Thread(target=self._run, name="falcon-log", daemon=True)
        self.thread.start()

    def record(self, record):
        frozen = copy.deepcopy(record)
        self.ring.append(frozen)
        if self.closed or self.error:
            return False
        try:
            self.queue.put_nowait(frozen)
            return True
        except queue.Full:
            self.dropped += 1
            self.error = "log queue overflow"
            return False

    def _run(self):
        try:
            with self.opener(self.path, "x", encoding="utf-8") as stream:
                while not self.stop.is_set() or not self.queue.empty():
                    try:
                        record = self.queue.get(timeout=0.05)
                    except queue.Empty:
                        continue
                    try:
                        serialized_at = time.perf_counter()
                        line = (
                            json.dumps(record, allow_nan=False, separators=(",", ":"))
                            + "\n"
                        )
                        self.serialization_times.append(
                            time.perf_counter() - serialized_at
                        )
                        size = len(line.encode())
                        if self.written + size > self.max_bytes:
                            raise OSError("log disk budget exceeded")
                        write_at = time.perf_counter()
                        stream.write(line)
                        stream.flush()
                        self.write_times.append(time.perf_counter() - write_at)
                        self.timed_records += 1
                        self.written += size
                    finally:
                        self.queue.task_done()
        except Exception as exc:
            self.error = f"{type(exc).__name__}: {exc}"

    def healthy(self):
        return not self.closed and self.error is None and self.thread.is_alive()

    def close(self):
        if self.closed:
            return
        self.closed = True
        self.stop.set()
        self.thread.join(timeout=1.0)
        if self.thread.is_alive():
            self.error = "log writer shutdown timeout"


def read_trace(path, max_bytes=1024 * 1024 * 1024):
    p = Path(path)
    if not p.is_file() or p.stat().st_size > max_bytes:
        raise ValueError("replay file missing or over budget")
    opener = gzip.open if p.suffix == ".gz" else open
    total = 0
    with opener(p, "rt", encoding="utf-8") as stream:
        while True:
            line = stream.readline(1024 * 1024 + 1)
            if not line:
                break
            size = len(line.encode("utf-8"))
            total += size
            if size > 1024 * 1024 or total > max_bytes:
                raise ValueError("replay record or decompressed trace exceeds budget")
            value = json.loads(
                line, parse_constant=lambda s: (_ for _ in ()).throw(ValueError(s))
            )
            if not isinstance(value, dict):
                raise ValueError("replay record is not an object")
            yield value
