"""Actual background monitor tests on temporary files and injected resource values.

No real model/config/source file is modified. Resource fault values are doubles;
file/config mutation and monitor thread startup/shutdown are actual operations.
"""

from __future__ import annotations

import os
from pathlib import Path
import sys
import time
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))

from sim2real.minimal import integrity  # noqa: E402


@pytest.fixture
def factory(tmp_path):
    monitors = []

    def create(*, interval=0.01):
        path = tmp_path / ("fixture-" + str(len(monitors)) + ".bin")
        path.write_bytes(b"original fixture bytes")
        config = {"test": {"number": 1}, "list": [1, 2]}
        monitor = integrity.IntegrityMonitor(
            [config],
            [path],
            output_dir=tmp_path,
            interval=interval,
            max_rss=10 * 1024**3,
            min_free=0,
        )
        monitors.append(monitor)
        return monitor, config, path

    yield create
    for monitor in monitors:
        monitor.close()
        assert not monitor.thread.is_alive()


def wait_for_reason(monitor, fragment, timeout=1.0):
    deadline = time.monotonic() + timeout
    while monitor.reason is None and time.monotonic() < deadline:
        time.sleep(0.002)
    assert monitor.reason is not None, "background poll did not detect fault"
    assert fragment in monitor.reason
    assert monitor.check() == monitor.reason
    return monitor.reason


def test_actual_monitor_thread_and_poll_no_fault_on_stable_temp_files(factory):
    monitor, _, _ = factory()
    before = monitor.last_poll
    deadline = time.monotonic() + 1
    while monitor.last_poll == before and time.monotonic() < deadline:
        time.sleep(0.002)
    assert monitor.thread.is_alive() and monitor.last_poll > before
    assert monitor.max_observed_rss > 0
    assert monitor.check() is None


@pytest.mark.parametrize("mutation", ["content", "replace_same_size", "delete"])
def test_actual_background_file_drift_is_latched_even_after_restoration(
    factory, mutation
):
    monitor, _, path = factory()
    original = path.read_bytes()
    if mutation == "content":
        path.write_bytes(b"changed")
    elif mutation == "replace_same_size":
        replacement = path.with_suffix(".replacement")
        replacement.write_bytes(b"x" * len(original))
        replacement.replace(path)
    else:
        path.unlink()
    reason = wait_for_reason(
        monitor, "file drift" if mutation != "delete" else "FileNotFoundError"
    )
    path.write_bytes(original)
    monitor.poll()
    assert monitor.check() == reason


def test_metadata_change_with_identical_content_does_not_claim_model_drift(factory):
    monitor, _, path = factory()
    previous = monitor.files[path.resolve()][0]
    # Linux native filesystems may give create/touch the same coarse timestamp.
    # Establish the intended metadata change explicitly without changing bytes.
    current = path.stat()
    os.utime(path, ns=(current.st_atime_ns, current.st_mtime_ns + 1_000_000_000))
    deadline = time.monotonic() + 1
    while monitor.files[path.resolve()][0] == previous and time.monotonic() < deadline:
        time.sleep(0.002)
    assert monitor.files[path.resolve()][0] != previous
    assert monitor.check() is None


@pytest.mark.parametrize("mutation", ["nested", "list", "nonfinite"])
def test_actual_background_configuration_drift_is_latched(factory, mutation):
    monitor, config, _ = factory()
    if mutation == "nested":
        config["test"]["number"] = 2
    elif mutation == "list":
        config["list"].append(3)
    else:
        config["test"]["number"] = float("nan")
    reason = wait_for_reason(
        monitor, "configuration drift" if mutation != "nonfinite" else "ValueError"
    )
    config["test"]["number"] = 1
    config["list"] = [1, 2]
    monitor.poll()
    assert monitor.check() == reason


def test_background_rss_limit_fault_uses_injected_resource_value(factory):
    monitor, _, _ = factory()
    monitor.process = SimpleNamespace(memory_info=lambda: SimpleNamespace(rss=101))
    monitor.max_rss = 100
    wait_for_reason(monitor, "RSS budget exceeded")


def test_background_disk_reserve_fault_uses_injected_resource_value(
    factory, monkeypatch
):
    monitor, _, _ = factory()
    monitor.min_free = 256 * 1024**2
    monkeypatch.setattr(
        integrity.shutil, "disk_usage", lambda _: SimpleNamespace(free=1)
    )
    wait_for_reason(monitor, "disk reserve exhausted")


def test_background_resource_query_exception_is_latched(factory):
    monitor, _, _ = factory()

    def unavailable():
        raise OSError("injected process inspection failure")

    monitor.process = SimpleNamespace(memory_info=unavailable)
    wait_for_reason(monitor, "injected process inspection failure")


def test_dead_background_thread_is_detected_without_filesystem_io(factory, monkeypatch):
    monitor, _, _ = factory()
    monitor.stop.set()
    monitor.thread.join(timeout=1)
    assert not monitor.thread.is_alive()

    def forbidden(*args, **kwargs):
        raise AssertionError("check() performed filesystem or resource work")

    monkeypatch.setattr(integrity.Path, "stat", forbidden)
    monkeypatch.setattr(integrity.shutil, "disk_usage", forbidden)
    assert monitor.check() == "integrity monitor unavailable"


def test_stale_background_poll_detected_with_no_filesystem_work(factory, monkeypatch):
    monitor, _, _ = factory(interval=10.0)
    monitor.last_poll = time.monotonic() - 1.01

    def forbidden(*args, **kwargs):
        raise AssertionError("check() performed filesystem or resource work")

    monkeypatch.setattr(integrity.Path, "stat", forbidden)
    monkeypatch.setattr(integrity.shutil, "disk_usage", forbidden)
    assert monitor.check() == "integrity monitor stale (TEST ONLY 1s)"


def test_close_is_idempotent_and_check_reports_unavailable(factory):
    monitor, _, _ = factory()
    monitor.close()
    monitor.close()
    assert monitor.closed and not monitor.thread.is_alive()
    assert monitor.check() == "integrity monitor unavailable"
