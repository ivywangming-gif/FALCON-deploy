"""Fresh-process, fixed-loopback actual SDK -> Engine -> HG SDK chain.

The plant is an instantaneous position-following test double, not physics or a
robot. --no-budget is explicitly a protocol/lifecycle diagnostic, never 50Hz
qualification. No real-mode transport exists in this script.
"""

from __future__ import annotations

import argparse
from collections import deque
import hashlib
import importlib.metadata
import json
import os
from pathlib import Path
import re
import sys
import threading
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

from sim2real.minimal.config import load_config, provenance  # noqa: E402
from sim2real.minimal.engine import Engine  # noqa: E402
from sim2real.minimal.protocol import (  # noqa: E402
    SIM_COMMAND_TOPIC,
    SIM_DOMAIN,
    SIM_STATE_TOPIC,
    SingleInstance,
    validate_hg,
)
from sim2real.minimal.runtime_log import RuntimeLogger, environment_metadata  # noqa: E402
from sim2real.minimal.state import StateReceiver  # noqa: E402


class LoopbackTestPlant:
    """Actual DDS boundaries around a deliberately nonphysical feedback source."""

    mode = "loopback-dds"

    def __init__(self, config, backend="python_sdk"):
        from sim2real.minimal.sdk_backend import create_transport

        self.transport = create_transport(config, backend=backend)
        self.config = config
        self.receiver = self.transport.receiver
        self.crc = self.transport.api.crc
        self.q = np.asarray(config["DEFAULT_DOF_ANGLES"], dtype=float)
        self.tick = 0
        self.lock = threading.Lock()
        self.state_published = 0
        self.command_received = 0
        self.closed = False
        self.errors = []
        self.stop = threading.Event()
        self.thread = None
        self.command_samples = deque(maxlen=10)
        self.command_sub = self.transport.make_subscriber("command", self.on_command)
        self.state_pub = self.transport.make_publisher("state")
        if not self.state_pub.wait_ready(2) or not self.transport.wait_ready(2):
            self.transport.close()
            raise RuntimeError("isolated startup matching failed")

    @property
    def total_sent(self):
        return self.transport.total_sent

    @property
    def state_received(self):
        return self.transport.state_received

    @property
    def last_accepted_target(self):
        return self.transport.last_accepted_target

    @property
    def control_confirmed(self):
        return self.transport.control_confirmed

    def on_command(self, message):
        try:
            assert self.crc.Crc(message) == message.crc
            assert validate_hg(self.config, message, 5)
            q = np.array([message.motor_cmd[m].q for m in self.config["JOINT2MOTOR"]])
            assert q.shape == (29,) and np.isfinite(q).all()
            with self.lock:
                self.q = q
                self.command_received += 1
                self.command_samples.append(q.tolist())
        except Exception as exc:
            self.errors.append("command callback: " + repr(exc))

    def state_loop(self):
        from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowState_

        deadline = time.monotonic()
        while not self.stop.is_set():
            try:
                message = unitree_hg_msg_dds__LowState_()
                message.mode_machine = 5
                message.mode_pr = 0
                message.imu_state.quaternion[:] = [1.0, 0.0, 0.0, 0.0]
                with self.lock:
                    q = self.q.copy()
                    self.tick = (self.tick + 20) % 2**32
                    message.tick = self.tick
                for j, m in enumerate(self.config["JOINT2MOTOR"]):
                    message.motor_state[m].q = float(q[j])
                message.crc = self.crc.Crc(message)
                assert (
                    self.state_pub.write(message, deadline=time.monotonic() + 0.02)
                    is True
                )
                self.state_published += 1
            except Exception as exc:
                self.errors.append("state publisher: " + repr(exc))
                return
            deadline += 0.02
            delay = deadline - time.monotonic()
            if delay < 0:
                deadline = time.monotonic()
                delay = 0
            self.stop.wait(delay)

    def start_feedback(self):
        assert self.thread is None or not self.thread.is_alive()
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self.state_loop, name="round2-dds-state")
        self.thread.start()

    def stop_feedback(self):
        self.stop.set()
        if self.thread is not None:
            self.thread.join(timeout=1)
            assert not self.thread.is_alive()

    def send(self, target, snapshot):
        return self.transport.send(target, snapshot)

    def close(self):
        if self.closed:
            return
        self.closed = True
        self.stop_feedback()
        self.transport.close()


def pause_until(deadline):
    delay = deadline - time.monotonic()
    if delay > 0:
        time.sleep(delay)


def policy_state(engine):
    return dict(
        history=engine.core.obs_buf_dict["actor_obs"].copy(),
        action=engine.core.last_policy_action.copy(),
        raw=engine.core.last_raw.copy(),
        model_input=engine.core.last_input.copy(),
        init_count=engine.init_count,
        history_commits=engine.history_commits,
    )


def assert_unchanged(engine, previous):
    current = policy_state(engine)
    for key, value in previous.items():
        if isinstance(value, np.ndarray):
            np.testing.assert_array_equal(current[key], value, err_msg=key)
        else:
            assert current[key] == value


def run_chain(args, *, progress):
    if not re.fullmatch(r"[a-z0-9-]+", args.label):
        raise ValueError("unsafe evidence label")
    out = ROOT / "sim2real/round2/evidence"
    out.mkdir(exist_ok=True, parents=True)
    result_path = out / (args.label + ".json")
    log_path = out / (args.label + ".jsonl")
    if result_path.exists() or log_path.exists():
        raise FileExistsError("refuse to overwrite previous evidence")
    assert SIM_DOMAIN == 177
    assert SIM_STATE_TOPIC == "rt/falcon_round2/lowstate"
    assert SIM_COMMAND_TOPIC == "rt/falcon_round2/lowcmd"
    report = dict(
        status="FAIL",
        scope="actual SDK/HG/CRC/DDS -> actual Engine -> SDK loopback chain",
        original_ik=args.original_ik,
        enforced_20ms_budget=not args.no_budget,
        policy_reference="original G1 8DoF IK"
        if args.original_ik
        else "fixed default upper reference",
        plant="instantaneous position-following double; no physics, no real robot",
        domain=SIM_DOMAIN,
        state_topic=SIM_STATE_TOPIC,
        command_topic=SIM_COMMAND_TOPIC,
        environment=environment_metadata(),
        cyclonedds_home=os.environ.get("CYCLONEDDS_HOME"),
        events=[],
        cycle_timings=[],
        period_s=[],
    )
    engine = plant = logger = instance = None
    config = None
    start = time.monotonic()
    try:
        instance = SingleInstance("falcon-round2-engine-dds-177")
        config = load_config()
        report["provenance"] = provenance(config)
        logger = RuntimeLogger(log_path, max_bytes=128 * 1024**2)
        logger.record(
            dict(
                kind="metadata",
                schema=2,
                scope=report["scope"],
                original_ik=args.original_ik,
                **report["provenance"],
            )
        )
        plant = LoopbackTestPlant(config, backend=args.sdk_backend)
        report["sdk_backend"] = args.sdk_backend
        report["interface"] = plant.transport.interface
        report["writer_qos"] = plant.transport.command_pub.actual_qos
        assert report["interface"] in ("lo0", "lo")
        plant.start_feedback()
        engine = Engine(
            config,
            plant,
            original_ik=args.original_ik,
            logger=logger,
            cancelled=lambda: progress.stop_requested,
        )
        deadline = time.monotonic() + 0.4
        while plant.receiver.snapshot() is None and time.monotonic() < deadline:
            time.sleep(0.002)
        snapshot = plant.receiver.snapshot()
        assert snapshot is not None and snapshot.valid
        engine.authorize_offline()
        assert engine.phase == "HOLD"
        progress.ready()
        schedule = [
            ("start", 4, [0, 0, 0]),
            ("neutral", 0, [0, 0, 0]),
            ("walk-R2", 16, [0, 0, 0]),
            ("move", 0, [0.2, 0.3, -0.2]),
            ("move-held", 0, [0.2, 0.3, -0.2]),
            ("zero-L2", 32, [0, 0, 0]),
            ("neutral", 0, [0, 0, 0]),
            ("pause", 2560, [0, 0, 0]),
            ("neutral", 0, [0, 0, 0]),
        ]
        initialized = False
        schedule_index = 0
        active_tail = 0
        sample_deadline = time.monotonic()
        previous_cycle = None
        for iteration in range(800):
            pause_until(sample_deadline)
            loop_started = time.perf_counter()
            now = time.monotonic()
            if previous_cycle is not None:
                report["period_s"].append(now - previous_cycle)
            previous_cycle = now
            sample_deadline = max(sample_deadline + 0.02, now)
            keys, axes, event = 0, [0, 0, 0], None
            if iteration == 1:
                keys, event = 1280, "initialize-A+X"
                initialized = True
            if (
                initialized
                and engine.phase in ("READY", "ACTIVE")
                and schedule_index < len(schedule)
            ):
                event, keys, axes = schedule[schedule_index]
                schedule_index += 1
            engine.input.remote(keys, axes, now)
            engine.cycle(budget=not args.no_budget, started_at=loop_started)
            report["cycle_timings"].append(dict(engine.last_timing))
            progress.advance()
            if event:
                report["events"].append(
                    dict(
                        event=event,
                        keys=keys,
                        axes=axes,
                        phase=engine.phase,
                        init_count=engine.init_count,
                        sent=plant.total_sent,
                        command_linear=engine.core.lin_vel_command.tolist(),
                        command_angular=engine.core.ang_vel_command.tolist(),
                        command_stand=engine.core.stand_command.tolist(),
                    )
                )
            if engine.phase == "FAULT":
                raise RuntimeError("premature engine fault: " + engine.reason)
            if schedule_index == len(schedule):
                active_tail += 1
                if active_tail >= 30:
                    break
        assert engine.phase == "ACTIVE" and engine.init_count == 501
        assert schedule_index == len(schedule)
        assert plant.total_sent >= 501 and plant.command_received > 0
        assert not plant.errors, plant.errors
        assert np.all(engine.kp == config["MOTOR_KP"])
        assert np.all(engine.kd == config["MOTOR_KD"])
        movement = next(e for e in report["events"] if e["event"] == "move")
        assert np.max(np.abs(movement["command_linear"])) > 0
        zero = next(e for e in report["events"] if e["event"] == "zero-L2")
        assert not np.any(zero["command_linear"]) and not np.any(
            zero["command_angular"]
        )
        stopped = next(e for e in report["events"] if e["event"] == "pause")
        assert stopped["command_stand"] == [[0]] and stopped["phase"] == "ACTIVE"
        report["workflow_completed"] = True
        plant.stop_feedback()
        stop_at = time.monotonic()
        report["sent_at_feedback_stop"] = plant.total_sent
        for _ in range(15):
            now = time.monotonic()
            engine.input.remote(0, [0, 0, 0], now)
            engine.cycle(budget=not args.no_budget)
            progress.advance()
            if engine.phase == "FAULT":
                break
            time.sleep(0.02)
        assert engine.phase == "FAULT"
        assert "stale" in engine.reason or "source tick" in engine.reason
        report["feedback_stop_to_fault_s"] = time.monotonic() - stop_at
        report["fault_reason"] = engine.reason
        sent, previous = plant.total_sent, policy_state(engine)
        time.sleep(0.05)  # settle commands accepted before fault
        received = plant.command_received
        for _ in range(5):
            engine.cycle(budget=not args.no_budget)
            progress.advance()
            time.sleep(0.02)
        assert plant.total_sent == sent and plant.command_received == received
        assert_unchanged(engine, previous)
        plant.start_feedback()
        for index in range(10):
            now = time.monotonic()
            engine.input.remote(0 if index % 2 == 0 else 4, [0, 0, 0], now)
            engine.authorize_offline()
            engine.cycle(budget=not args.no_budget)
            progress.advance()
            time.sleep(0.02)
        assert engine.phase == "FAULT" and plant.total_sent == sent
        assert plant.command_received == received
        assert_unchanged(engine, previous)
        assert any(r["kind"] == "fault" for r in engine.ring)
        report.update(
            status="PASS",
            no_post_fault_packet_or_history=True,
            reconnect_did_not_recover=True,
            qualification=(
                "protocol/lifecycle diagnostic only; 20ms budget disabled"
                if args.no_budget
                else "isolated desktop chain with deadline guard; not target-machine qualification"
            ),
        )
    except Exception as exc:
        report["error"] = type(exc).__name__ + ": " + str(exc)
    finally:
        if engine is not None:
            report.update(
                final_phase=engine.phase,
                history_commits=engine.history_commits,
                init_count=engine.init_count,
                engine_reason=engine.reason,
            )
        if plant is not None:
            report.update(
                total_sent=plant.total_sent,
                command_received=plant.command_received,
                state_published=plant.state_published,
                state_received=plant.state_received,
                callback_errors=plant.errors,
                last_command_samples=list(plant.command_samples),
            )
        if engine is not None:
            engine.phase = "SHUTDOWN"
            progress.quiescent()
        if logger is not None:
            logger.record(
                dict(kind="shutdown", time=time.monotonic(), status=report["status"])
            )
        if engine is not None:
            engine.close()
        elif plant is not None:
            plant.close()
        if logger is not None:
            logger.close()
            report["logger_error"] = logger.error
        if instance is not None:
            instance.close()
        report["wall_seconds"] = time.monotonic() - start
        if config is not None:
            report["end_provenance"] = provenance(config)
            report["source_unchanged"] = (
                report.get("provenance") == report["end_provenance"]
            )
            if not report["source_unchanged"]:
                report["status"] = "FAIL"
                report["error"] = "source/config/model changed during DDS run"
        report["script_sha256"] = hashlib.sha256(
            Path(__file__).read_bytes()
        ).hexdigest()
        report["sdk_version"] = importlib.metadata.version("unitree_sdk2py")
        report["cyclonedds_python_version"] = importlib.metadata.version("cyclonedds")
        for name in ("period_s",):
            values = np.asarray(report[name])
            report[name + "_summary"] = (
                {
                    "mean": float(values.mean()),
                    "p50": float(np.percentile(values, 50)),
                    "p95": float(np.percentile(values, 95)),
                    "p99": float(np.percentile(values, 99)),
                    "p99_9": float(np.percentile(values, 99.9)),
                    "max": float(values.max()),
                    "over_20ms_count": int(np.count_nonzero(values > 0.02)),
                    "over_20ms_ratio": float(np.mean(values > 0.02)),
                }
                if values.size
                else {}
            )
        with result_path.open("x") as stream:
            json.dump(report, stream, indent=2, allow_nan=False)
            stream.write("\n")
    print(
        json.dumps(
            {
                k: v
                for k, v in report.items()
                if k not in ("cycle_timings", "period_s", "last_command_samples")
            },
            indent=2,
        )
    )
    return {
        k: v
        for k, v in report.items()
        if k not in ("cycle_timings", "period_s", "last_command_samples")
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--label", required=True)
    parser.add_argument("--original-ik", action="store_true")
    parser.add_argument(
        "--sdk-backend", choices=("python_sdk", "cpp_sdk"), default="python_sdk"
    )
    parser.add_argument("--no-budget", action="store_true")
    args = parser.parse_args()
    from sim2real.minimal.supervisor import run_supervised

    result = run_supervised(
        "sim2real.round2.dds_engine_chain", "run_chain", args=(args,)
    )
    print(json.dumps(result, indent=2))
    return (
        0
        if result["status"] == "COMPLETED" and result["result"]["status"] == "PASS"
        else 1
    )


if __name__ == "__main__":
    raise SystemExit(main())
