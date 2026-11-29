"""Actual fixed-SDK unmatched Write latency, in a fresh loopback-only process."""

from __future__ import annotations

import json
import os
from pathlib import Path
import subprocess
import sys
import time


ROOT = Path(__file__).resolve().parents[3]


def test_actual_unmatched_sdk_timeout_is_not_10ms_and_engine_rolls_back():
    source = r"""
import hashlib, json, time
import numpy as np
from pathlib import Path
from sim2real.minimal.config import load_config
from sim2real.minimal.engine import Engine, MemoryRobot
from sim2real.minimal.protocol import initialize_loopback, build_hg, SIM_DOMAIN, SIM_COMMAND_TOPIC
from unitree_sdk2py.core import channel
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_
from cyclonedds.internal import DDS

interface = initialize_loopback()
assert SIM_DOMAIN == 177 and interface in ('lo0', 'lo')
assert SIM_COMMAND_TOPIC == 'rt/falcon_round2/lowcmd'
config = load_config()
publisher = channel.ChannelPublisher(SIM_COMMAND_TOPIC, LowCmd_)
publisher.Init()
writer = publisher._ChannelPublisher__channel._Channel__writer
matched = lambda: writer._Writer__publication_matched_count
assert matched() == 0, 'unmatched test requires no concurrent DDS reader'
message = build_hg(config, config['DEFAULT_DOF_ANGLES'], 5)
started = time.perf_counter()
result = publisher.Write(message, 0.01)
elapsed = time.perf_counter() - started
assert result is False and elapsed >= 0.08
assert matched() == 0

class UnmatchedRobot(MemoryRobot):
    mode = 'loopback-dds'
    attempts = 0
    write_elapsed = None
    def send(self, target, snapshot):
        self.attempts += 1
        msg = build_hg(self.config, target, snapshot.mode_machine)
        begin = time.perf_counter()
        accepted = publisher.Write(msg, 0.01)
        self.write_elapsed = time.perf_counter() - begin
        if accepted is True:
            self.total_sent += 1
            self.last_accepted_target = np.array([m.q for m in msg.motor_cmd[:29]])
        return accepted

robot = UnmatchedRobot(config)
engine = Engine(config, robot, original_ik=False)
def state():
    return dict(history=engine.core.obs_buf_dict['actor_obs'].copy(),
        action=engine.core.last_policy_action.copy(),raw=engine.core.last_raw.copy(),
        model_input=engine.core.last_input.copy(),reference=engine.core.ref_upper_dof_pos.copy(),
        phase_time=engine.core.phase_time.copy(),init_count=engine.init_count,
        history_commits=engine.history_commits)
try:
    robot.update()
    engine.authorize_offline()
    before = state()
    engine.input.keyboard('i')
    started = time.perf_counter()
    assert engine.cycle(budget=True) is None
    cycle_elapsed = time.perf_counter() - started
    assert engine.phase == 'FAULT' and 'send rejected' in engine.reason
    assert robot.attempts == 1 and robot.total_sent == 0
    assert robot.write_elapsed >= 0.08
    for name, value in before.items():
        if isinstance(value, np.ndarray):np.testing.assert_array_equal(state()[name], value)
        else:assert state()[name] == value
    assert any(r['kind']=='fault' for r in engine.ring)
    reason=engine.reason
    for key in ('i',']','o',']'):
        robot.update();engine.authorize_offline();engine.input.keyboard(key)
        assert engine.cycle(budget=True) is None
    assert engine.phase == 'FAULT' and engine.reason == reason
    assert robot.attempts == 1 and robot.total_sent == 0
    report=dict(status='PASS', interface=interface,domain=SIM_DOMAIN,topic=SIM_COMMAND_TOPIC,
        requested_timeout_s=0.01,direct_result=False,direct_elapsed_s=elapsed,
        engine_write_elapsed_s=robot.write_elapsed,engine_cycle_elapsed_s=cycle_elapsed,
        engine_phase=engine.phase,engine_reason=engine.reason,engine_write_attempts=robot.attempts,
        local_accepted_packets=robot.total_sent,history_commits=engine.history_commits,
        init_count=engine.init_count,transaction_restored=True,fault_record_in_ring=True,
        recovery_attempts_rejected=4,publication_matched_count=matched(),
        sdk_channel_sha256=hashlib.sha256(Path(channel.__file__).read_bytes()).hexdigest(),
        loaded_native_library=DDS._dll_handle._name,
        scope='Actual SDK unmatched Write and whole Engine with real ONNX/synthetic feedback; no DDS subscriber, no IK, no physical robot',
        limitation='timeout=.01 is not a 10ms or 20ms hard deadline; no native preemption or in-flight recall established')
    print('UNMATCHED_RESULT='+json.dumps(report))
finally:
    engine.close()
    publisher.Close()
"""
    prefix = Path(os.environ.get("FALCON_LOCAL_PREFIX", ROOT / ".local")) / "cyclonedds"
    environment = {
        **os.environ,
        "PYTHONPATH": str(ROOT),
        **({"CYCLONEDDS_HOME": str(prefix)} if prefix.is_dir() else {}),
    }
    result = subprocess.run(
        [sys.executable, "-c", source],
        cwd=ROOT,
        env=environment,
        capture_output=True,
        text=True,
        timeout=20,
    )
    assert result.returncode == 0, result.stdout + result.stderr
    reports = [
        json.loads(line.split("=", 1)[1])
        for line in result.stdout.splitlines()
        if line.startswith("UNMATCHED_RESULT=")
    ]
    assert len(reports) == 1
    report = reports[0]
    report["run_time_ns"] = time.time_ns()
    evidence = ROOT / "sim2real/round2/evidence/sdk-unmatched-write.json"
    previous = json.loads(evidence.read_text()) if evidence.exists() else {"runs": []}
    previous["runs"].append(report)
    previous["latest"] = report
    evidence.write_text(json.dumps(previous, indent=2) + "\n")
