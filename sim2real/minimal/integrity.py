"""Latched background integrity/resource monitor, never filesystem work in cycle.

Polling (250ms), staleness (1s), RSS and free-space limits are OFFLINE TEST ONLY.
A polling monitor cannot close the interval between observation and a file change.
Loaded ONNX bytes are immutable for the lifetime of the session.
"""

from __future__ import annotations

import hashlib
import json
from pathlib import Path
import shutil
import threading
import time


def canonical(value):
    return json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False)


class IntegrityMonitor:
    def __init__(
        self,
        configs,
        paths,
        *,
        output_dir=None,
        interval=0.25,
        max_rss=2 * 1024**3,
        min_free=256 * 1024**2,
    ):
        import psutil

        self.process = psutil.Process()
        self.configs = list(configs)
        self.expected_configs = [canonical(c) for c in self.configs]
        self.files = {}
        for path in paths:
            p = Path(path).resolve()
            self.files[p] = (self.signature(p), hashlib.sha256(p.read_bytes()).digest())
        self.output_dir = Path(output_dir or ".").resolve()
        self.interval = interval
        self.max_rss, self.min_free = max_rss, min_free
        self.reason = None
        self.last_poll = time.monotonic()
        self.max_observed_rss = 0
        self.closed = False
        self.stop = threading.Event()
        self.poll()
        if self.reason:
            raise RuntimeError(self.reason)
        self.thread = threading.Thread(
            target=self.run, name="falcon-integrity", daemon=True
        )
        self.thread.start()

    @staticmethod
    def signature(path):
        s = path.stat()
        return s.st_dev, s.st_ino, s.st_size, s.st_mtime_ns, s.st_ctime_ns

    def poll(self):
        if self.reason:
            return
        try:
            for c, expected in zip(self.configs, self.expected_configs, strict=True):
                if canonical(c) != expected:
                    raise RuntimeError("configuration drift")
            for path, (signature, digest) in self.files.items():
                changed = self.signature(path) != signature
                if changed:
                    if hashlib.sha256(path.read_bytes()).digest() != digest:
                        raise RuntimeError("file drift: " + str(path))
                    self.files[path] = (self.signature(path), digest)
            rss = self.process.memory_info().rss
            self.max_observed_rss = max(self.max_observed_rss, rss)
            if rss > self.max_rss:
                raise RuntimeError("TEST ONLY process RSS budget exceeded")
            if shutil.disk_usage(self.output_dir).free < self.min_free:
                raise RuntimeError("TEST ONLY disk reserve exhausted")
            self.last_poll = time.monotonic()
        except Exception as exc:
            self.reason = f"{type(exc).__name__}: {exc}"

    def run(self):
        while not self.stop.wait(self.interval):
            self.poll()

    def check(self):
        if self.reason:
            return self.reason
        if self.closed or not self.thread.is_alive():
            return "integrity monitor unavailable"
        if time.monotonic() - self.last_poll > 1:
            return "integrity monitor stale (TEST ONLY 1s)"
        return None

    def close(self):
        if self.closed:
            return
        self.closed = True
        self.stop.set()
        self.thread.join(timeout=1)


def runtime_paths(config):
    from .config import ROOT

    files = [
        p
        for p in (ROOT / "sim2real").rglob("*.py")
        if not set(p.parts) & {"round2", "__pycache__", "tests", "validation"}
    ]
    files += [
        Path(config[k])
        for k in ("config_path", "model_path", "ASSET_FILE", "ROBOT_SCENE")
    ]
    files += list((ROOT / "sim2real/minimal").glob("*.json"))
    # Cover included XML and every URDF/MuJoCo mesh, not just the root scene.
    files += [
        p for p in (ROOT / "humanoidverse/data/robots/g1").rglob("*") if p.is_file()
    ]
    return sorted(set(files))
