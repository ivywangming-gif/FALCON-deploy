"""Actual official Linux ELF SDK2 and HG DDS tests; domain177/lo only.
Run in a network namespace containing only loopback. No standard robot topics.
"""
import importlib
import math
import sys
import os
import json
import subprocess
import threading
import time
import unittest

sdk = importlib.import_module("falcon_sdk2_native")


def until(predicate, timeout=2):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        value = predicate()
        if value:
            return value
        time.sleep(.002)
    raise AssertionError("native DDS observation timeout")


class NativeTests(unittest.TestCase):
    def pair(self):
        t = sdk.Transport("lo")
        p = sdk.TestPeer()
        self.addCleanup(t.close)
        self.addCleanup(p.close)
        t.open()
        p.open()
        self.assertTrue(t.wait_ready(2))
        self.assertTrue(p.wait_ready(2))
        return t, p

    def state(self, t, p, tick=1, **updates):
        before = t.state_snapshot()["sequence"]
        data = {"tick": tick, "q": [i / 100 for i in range(35)],
                "dq": [-i / 200 for i in range(35)],
                "tau_est": [i / 300 for i in range(35)],
                "quaternion": [1., 0., 0., 0.], "mode_machine": 5}
        data.update(updates)
        self.assertTrue(p.publish_state(data))
        return until(lambda: (s := t.state_snapshot())["sequence"] > before and s)

    def command(self, t, s, **updates):
        args = dict(q=[i / 100 for i in range(29)], dq=[i / 200 for i in range(29)],
                    kp=[40 + i for i in range(29)], kd=[1 + i / 100 for i in range(29)],
                    tau=[i / 300 for i in range(29)], mode_machine=5, mode_pr=0,
                    deadline_ns=time.monotonic_ns() + 20_000_000,
                    source_sequence=s["sequence"])
        args.update(updates)
        return t.send(**args)

    def test_01_import_and_constructor_have_no_dds_threads(self):
        def threads():
            from pathlib import Path
            return len(list(Path("/proc/self/task").iterdir()))
        before = threads()
        t = sdk.Transport("lo")
        self.assertEqual(threads(), before)
        self.assertEqual(t.state_snapshot()["sequence"], 0)
        self.assertFalse(t.enable_send())
        t.close()
        t.close()
        with self.assertRaises(RuntimeError):
            t.open()

    def test_02_isolation_boundary(self):
        for kwargs in ({"domain": 0}, {"nic": "eth0"}, {"command_topic": "rt/lowcmd"}):
            with self.assertRaises(ValueError):
                sdk.Transport(**({"nic": "lo"} | kwargs))
        with self.assertRaises(ValueError):
            sdk.TestPeer("eth0", 0, "rt/lowcmd", "rt/lowstate", "rt/wirelesscontroller", False)
        with self.assertRaises(ValueError):
            sdk.MotionSwitcher("lo")

    def test_19_import_has_no_dds_entities_or_threads(self):
        code = """from pathlib import Path
import json

def inventory():
    sockets = []
    for fd in Path('/proc/self/fd').iterdir():
        try:
            if str(fd.readlink()).startswith('socket:'):
                sockets.append(fd.name)
        except FileNotFoundError:
            pass
    return [len(list(Path('/proc/self/task').iterdir())), len(sockets)]
before = inventory()
import falcon_sdk2_native
print(json.dumps([before, inventory()]))
"""
        result = subprocess.run([sys.executable, "-c", code], text=True,
                                capture_output=True, check=True, env=os.environ)
        before, after = json.loads(result.stdout)
        self.assertEqual(before, after)

    def test_20_repeated_close_releases_native_threads(self):
        from pathlib import Path
        def count():
            return len(list(Path('/proc/self/task').iterdir()))
        baseline = count()
        for _ in range(3):
            t, p = self.pair()
            self.state(t, p)
            t.close()
            p.close()
        until(lambda: count() <= baseline, 2)
        self.assertEqual(count(), baseline)

    def test_18_direct_real_binding_requires_review_before_dds(self):
        from pathlib import Path
        threads_before = len(list(Path("/proc/self/task").iterdir()))
        t = sdk.Transport("eth0", 0, "rt/lowcmd", "rt/lowstate", "rt/wirelesscontroller", False)
        self.addCleanup(t.close)
        with self.assertRaises(PermissionError):
            t.open()
        with self.assertRaises(PermissionError):
            t.enable_send()
        s = sdk.MotionSwitcher("eth0")
        self.addCleanup(s.close)
        with self.assertRaises(PermissionError):
            s.open()
        with self.assertRaises(PermissionError):
            s.query()
        with self.assertRaises(PermissionError):
            s.release_authorized("untrusted string cannot replace signed permit")
        self.assertEqual(len(list(Path("/proc/self/task").iterdir())), threads_before)
        self.assertEqual(t.state_snapshot()["sequence"], 0)

    def test_03_actual_qos_and_atomic_hg_state(self):
        t, p = self.pair()
        s = self.state(t, p)
        self.assertTrue(s["valid"])
        self.assertTrue(s["crc_ok"])
        self.assertEqual(s["tick"], 1)
        self.assertEqual(len(s["q"]), 35)
        for i in range(35):
            self.assertAlmostEqual(s["q"][i], i / 100, places=6)
            self.assertAlmostEqual(s["dq"][i], -i / 200, places=6)
            self.assertAlmostEqual(s["tau_est"][i], i / 300, places=6)
        self.assertAlmostEqual(s["received_at"], s["received_at_ns"] / 1e9)
        q = t.qos_info()
        self.assertEqual(q, {"reliability": 1, "max_blocking_ns": 0,
            "history_depth": 1, "max_samples": 1, "max_instances": 1,
            "max_samples_per_instance": 1, "lifespan_ns": 20_000_000, "volatile": True})

    def test_04_one_shot_actual_command_35_slots(self):
        t, p = self.pair()
        s = self.state(t, p)
        self.assertTrue(t.enable_send())
        r = self.command(t, s)
        self.assertTrue(r["accepted"], r)
        self.assertTrue(r["native_called"])
        c = until(lambda: (c := p.command_snapshot())["sequence"] and c)
        self.assertTrue(c["crc_ok"])
        self.assertEqual(c["crc"], r["crc"])
        self.assertEqual(c["mode_machine"], 5)
        self.assertEqual(c["mode_pr"], 0)
        for i in range(29):
            self.assertEqual(c["mode"][i], 1)
            self.assertAlmostEqual(c["q"][i], i / 100, places=6)
            self.assertAlmostEqual(c["kp"][i], 40 + i, places=6)
        for key in ("mode", "q", "dq", "kp", "kd", "tau"):
            self.assertEqual(c[key][29:], [0] * 6)
        sequence = c["sequence"]
        time.sleep(.08)
        self.assertEqual(p.command_snapshot()["sequence"], sequence)

    def test_05_invalid_crc_replaces_latest_and_latches(self):
        t, p = self.pair()
        s = self.state(t, p)
        self.assertTrue(t.enable_send())
        self.assertTrue(p.publish_state({"tick": 2, "quaternion": [1, 0, 0, 0]}, True))
        bad = until(lambda: (v := t.state_snapshot())["sequence"] > s["sequence"] and v)
        self.assertFalse(bad["valid"])
        self.assertFalse(bad["crc_ok"])
        good = self.state(t, p, 3)
        self.assertTrue(good["valid"])
        self.assertFalse(t.enable_send())
        self.assertFalse(self.command(t, good)["native_called"])
        self.assertEqual(p.command_snapshot()["sequence"], 0)

    def test_06_duplicate_and_out_of_order_source(self):
        t, p = self.pair()
        self.state(t, p, 10)
        self.assertTrue(self.state(t, p, 10)["valid"])
        self.assertFalse(self.state(t, p, 9)["valid"])
        self.assertTrue(self.state(t, p, 11)["valid"])

    def test_17_duplicate_does_not_refresh_source_progress(self):
        t, p = self.pair()
        first = self.state(t, p, 10)
        self.assertTrue(t.enable_send())
        time.sleep(.035)
        duplicate = self.state(t, p, 10)
        self.assertTrue(duplicate["valid"])
        self.assertEqual(duplicate["source_progress_at_ns"], first["source_progress_at_ns"])
        time.sleep(.03)
        r = self.command(t, duplicate)
        self.assertFalse(r["accepted"])
        self.assertFalse(r["native_called"])
        self.assertIn("progress stale", r["reason"])

    def test_07_source_tick_wrap(self):
        t, p = self.pair()
        self.assertTrue(self.state(t, p, 0xfffffff0)["valid"])
        self.assertTrue(self.state(t, p, 1)["valid"])

    def test_08_nan_and_motor_health_invalid(self):
        t, p = self.pair()
        self.assertFalse(self.state(t, p, 1, q=[math.nan] + [0] * 34)["valid"])
        self.assertFalse(self.state(t, p, 2, motor_status=[1] + [0] * 34)["valid"])
        self.assertFalse(self.state(t, p, 3, quaternion=[0, 0, 0, 0])["valid"])

    def test_09_expired_command_and_no_auto_resume(self):
        t, p = self.pair()
        s = self.state(t, p)
        self.assertTrue(t.enable_send())
        r = self.command(t, s, deadline_ns=time.monotonic_ns() - 1)
        self.assertFalse(r["accepted"])
        self.assertFalse(r["native_called"])
        self.assertFalse(t.enable_send())
        self.assertFalse(self.command(t, s)["native_called"])

    def test_10_stale_source_and_revocation(self):
        t, p = self.pair()
        s = self.state(t, p)
        self.assertTrue(t.enable_send())
        time.sleep(.065)
        r = self.command(t, s)
        self.assertFalse(r["accepted"])
        self.assertFalse(r["native_called"])
        s = self.state(t, p, 2)
        self.assertFalse(t.enable_send())
        self.assertFalse(self.command(t, s)["native_called"])

    def test_11_fresh_new_frame_does_not_invalidate_source_frame(self):
        t, p = self.pair()
        old = self.state(t, p)
        self.assertTrue(t.enable_send())
        self.state(t, p, 2)
        self.assertTrue(self.command(t, old)["accepted"])

    def test_12_missing_source_and_gains_latch(self):
        for updates in ({"source_sequence": 900}, {"kp": [-1] * 29}, {"q": [0] * 28}, {"dq": [math.inf] * 29}):
            t, p = self.pair()
            s = self.state(t, p)
            self.assertTrue(t.enable_send())
            r = self.command(t, s, **updates)
            self.assertFalse(r["accepted"])
            self.assertFalse(r["native_called"])
            self.assertFalse(t.enable_send())
            t.close()
            p.close()

    def test_13_remote_official_message(self):
        t, p = self.pair()
        self.assertTrue(p.publish_remote({"axes": [.1, -.2, .3, -.4], "keys": 65535}))
        r = until(lambda: (r := t.remote_snapshot())["sequence"] and r)
        self.assertTrue(r["valid"])
        self.assertEqual(r["keys"], 65535)
        for a, b in zip(r["axes"], [.1, -.2, .3, -.4]):
            self.assertAlmostEqual(a, b, places=6)
        self.assertTrue(p.publish_remote({"axes": [math.nan, 0, 0, 0]}))
        self.assertFalse(until(lambda: (v := t.remote_snapshot())["sequence"] > r["sequence"] and v)["valid"])

    def test_14_unmatched_timeout_releases_gil_and_latches(self):
        t = sdk.Transport("lo")
        self.addCleanup(t.close)
        t.open()
        n = [0]
        running = threading.Event()
        running.set()
        def worker():
            while running.is_set():
                n[0] += 1
                time.sleep(.001)
        th = threading.Thread(target=worker)
        th.start()
        try:
            self.assertFalse(t.wait_ready(.05))
        finally:
            running.clear()
            th.join()
        self.assertGreater(n[0], 10)
        p = sdk.TestPeer()
        self.addCleanup(p.close)
        p.open()
        self.assertFalse(t.wait_ready(.05))
        self.assertFalse(t.enable_send())

    def test_16_disconnect_and_reconnect_do_not_resume(self):
        t, p = self.pair()
        s = self.state(t, p)
        self.assertTrue(t.enable_send())
        p.close()
        until(lambda: t.matched() == 0, 3)
        r = self.command(t, s)
        self.assertFalse(r["native_called"])
        self.assertFalse(r["accepted"])
        replacement = sdk.TestPeer()
        self.addCleanup(replacement.close)
        replacement.open()
        self.assertTrue(replacement.wait_ready(2))
        self.state(t, replacement, 2)
        self.assertFalse(t.enable_send())
        self.assertFalse(t.wait_ready(.01))
        self.assertEqual(replacement.command_snapshot()["sequence"], 0)

    def test_15_close_and_manual_revoke(self):
        t, p = self.pair()
        s = self.state(t, p)
        self.assertTrue(t.enable_send())
        t.revoke("test explicit revocation")
        self.assertFalse(self.command(t, s)["native_called"])
        self.assertFalse(t.enable_send())
        t.close()
        t.close()
        self.assertFalse(self.command(t, s)["accepted"])
        self.assertEqual(t.matched(), 0)


if __name__ == "__main__":
    if sys.platform != "linux":
        raise SystemExit("Native tests require Linux and pinned actual SDK ELF")
    unittest.main(verbosity=2)
