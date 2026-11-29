"""Ephemeral test signatures never install a trusted key or touch robot DDS."""

from __future__ import annotations

import base64
import json
from pathlib import Path
import time

import pytest
from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PrivateKey
from cryptography.hazmat.primitives.serialization import Encoding, PublicFormat

from sim2real import admission
from sim2real.minimal.config import load_config, sha256


class Monitor:
    problem = None

    def check(self):
        return self.problem


@pytest.fixture
def signed_review(tmp_path, monkeypatch):
    # Ephemeral test key exists in memory only. The real administrator store and
    # root ownership verification are not modified by this fixture.
    private = Ed25519PrivateKey.generate()
    public = base64.b64encode(
        private.public_key().public_bytes(Encoding.Raw, PublicFormat.Raw)
    ).decode()
    keys = {"unit-test-untrusted-outside-pytest": public}
    store = tmp_path / "test-only-public-keys.json"
    store.write_text(json.dumps(keys))
    monkeypatch.setattr(admission, "TRUSTED_KEYS", store)
    monkeypatch.setattr(admission, "_read_trusted_keys", lambda: keys)
    config = load_config()
    p = dict(
        schema=1,
        review_id="TEST ONLY; NO LABORATORY APPROVAL",
        scopes=["connect", "readonly", "release", "motion"],
        not_before=time.time() - 1,
        expires_at=time.time() + 60,
        model_sha256=sha256(config["model_path"]),
        config_sha256=sha256(config["config_path"]),
        code_sha256=admission.deployment_digest(),
        environment=admission.environment_identity(),
        communication=dict(
            interface="test-not-opened",
            domain=0,
            state_topic="rt/lowstate",
            command_topic="rt/lowcmd",
            wireless_topic="rt/wirelesscontroller",
        ),
        conditions={
            **dict.fromkeys(admission._HARDWARE, True),
            "takeover_max_delta_rad": 0.05,
            "writer_qos_profile": "reliable0-volatile-keep1-resource1-lifespan20ms",
        },
    )

    def make(update=None):
        payload = json.loads(json.dumps(p))
        if update:
            update(payload)
        signature = base64.b64encode(
            private.sign(admission.canonical(payload))
        ).decode()
        path = tmp_path / "test-only-review.json"
        path.write_text(
            json.dumps(
                dict(key_id=next(iter(keys)), payload=payload, signature=signature)
            )
        )
        return path, config

    return make


def test_signature_and_bindings_pass_only_with_live_monitor(signed_review):
    path, config = signed_review()
    permit = admission.verify_review(path, config, scope="motion")
    assert permit.check(scope="connect")
    monitor = Monitor()
    permit.attach_monitor(monitor)
    assert permit.check(scope="motion")
    copy = permit.communication
    copy["domain"] = 177
    assert permit.communication["domain"] == 0
    monitor.problem = "review file drift"
    with pytest.raises(PermissionError, match="review file drift"):
        permit.check(scope="motion")
    monitor.problem = None
    with pytest.raises(PermissionError):
        permit.check(scope="connect")
    assert permit.revoked


@pytest.mark.parametrize(
    "field", ["model_sha256", "config_sha256", "code_sha256", "environment"]
)
def test_review_is_bound_to_all_artifacts_and_machine(signed_review, field):
    path, config = signed_review(lambda p: p.__setitem__(field, "different"))
    with pytest.raises(PermissionError, match="binding mismatch"):
        admission.verify_review(path, config, scope="motion")


@pytest.mark.parametrize(
    "update",
    [
        lambda p: p["conditions"].__setitem__("independent_estop", False),
        lambda p: p["conditions"].__setitem__(
            "policy_50hz_single_send_verified", False
        ),
        lambda p: p["conditions"].__setitem__("writer_qos_profile", "unreviewed"),
        lambda p: p["conditions"].pop("takeover_max_delta_rad"),
    ],
)
def test_incomplete_hardware_review_cannot_authorize_motion(signed_review, update):
    path, config = signed_review(update)
    with pytest.raises(PermissionError):
        admission.verify_review(path, config, scope="motion")


def test_readonly_is_not_release_or_motion(signed_review):
    path, config = signed_review(
        lambda p: p.__setitem__("scopes", ["connect", "readonly"])
    )
    permit = admission.verify_review(path, config, scope="readonly")
    permit.attach_monitor(Monitor())
    assert permit.check(scope="readonly")
    with pytest.raises(PermissionError):
        permit.check(scope="release")
    assert permit.revoked


@pytest.mark.parametrize("observed_mode", [5, 6])
def test_readonly_session_requires_signed_configured_machine_mode(
    tmp_path, monkeypatch, signed_review, observed_mode
):
    from sim2real import deployment
    from sim2real.minimal.engine import MemoryRobot

    _, original_config = signed_review()
    config_path = tmp_path / "configured-machine.yaml"
    config_path.write_text(
        Path(original_config["config_path"]).read_text().replace(
            "MODE_MACHINE: 5", "MODE_MACHINE: 6"
        )
    )

    def bind_config(payload):
        payload["scopes"] = ["connect", "readonly"]
        payload["config_sha256"] = sha256(config_path)

    path, _ = signed_review(bind_config)
    monkeypatch.setattr(deployment, "TRUSTED_KEYS", admission.TRUSTED_KEYS)
    made = []

    class ReadonlyMemoryTransport(MemoryRobot):
        def poll(self):
            frame = self.update()
            self.receiver.ingest(
                frame.data, tick=self.tick, mode_machine=observed_mode
            )

        def query_control(self):
            return {"conflict": False}

    def factory(config, backend, **kwargs):
        assert backend == "cpp_sdk" and kwargs["mode"] == "real-readonly"
        made.append(ReadonlyMemoryTransport(config))
        return made[-1]

    options = dict(
        mode="real-readonly", config=str(config_path), review_file=str(path),
        seconds=0.04, output_dir=str(tmp_path), label="readonly-mode",
    )
    if observed_mode == 6:
        result = deployment.run_session(options, transport_factory=factory)
        assert result["status"] == "PASS" and result["cycles"] > 0
    else:
        with pytest.raises(RuntimeError, match="unexpected mode_machine"):
            deployment.run_session(options, transport_factory=factory)
    assert made[0].closed and made[0].total_sent == 0


def test_expired_review_and_bad_signature_rejected(signed_review):
    path, config = signed_review(
        lambda p: p.__setitem__("expires_at", time.time() - 0.5)
    )
    with pytest.raises(PermissionError, match="expired"):
        admission.verify_review(path, config, scope="motion")
    path, config = signed_review()
    p = json.loads(path.read_text())
    p["payload"]["communication"]["interface"] = "changed-after-signing"
    path.write_text(json.dumps(p))
    with pytest.raises(Exception):
        admission.verify_review(path, config, scope="motion")


def test_no_unmonitored_motion_or_forged_permit(signed_review):
    path, config = signed_review()
    permit = admission.verify_review(path, config, scope="motion")
    with pytest.raises(PermissionError, match="monitor is absent"):
        permit.check(scope="motion")
    with pytest.raises(PermissionError):
        admission.require_permit(object(), scope="motion")
    with pytest.raises(PermissionError):
        admission.ReviewPermit({}, path, "", "")


def test_communication_binding_rejects_test_topics_in_real_review(signed_review):
    path, config = signed_review(
        lambda p: p["communication"].__setitem__(
            "command_topic", "rt/falcon_round2/lowcmd"
        )
    )
    with pytest.raises(PermissionError, match="standard robot communication"):
        admission.verify_review(path, config, scope="motion")


def test_administrator_store_cannot_be_replaced_by_user_path(tmp_path, monkeypatch):
    store = tmp_path / "keys.json"
    store.write_text("{}")
    # Linux isolation jobs run as root; force an actually untrusted mode instead
    # of assuming pytest's temporary files belong to an unprivileged account.
    store.chmod(0o666)
    monkeypatch.setattr(admission, "TRUSTED_KEYS", store)
    with pytest.raises(PermissionError, match="untrusted administrator key path"):
        admission._read_trusted_keys()


def test_review_change_between_signature_and_monitor_is_rejected(signed_review):
    path, config = signed_review()
    permit = admission.verify_review(path, config, scope="motion")
    path.write_text(path.read_text() + "\n")
    with pytest.raises(PermissionError, match="changed during startup"):
        permit.attach_monitor(Monitor())
    assert permit.revoked


def test_sampling_skip_cannot_drop_pending_real_takeover_review(
    signed_review, monkeypatch
):
    """Real permission type, memory transport only; no SDK/DDS or lab approval."""
    from sim2real.minimal.engine import Engine, MemoryRobot

    # The entry ramp reduces the first step; the independently reviewed bound
    # still applies to that actual step, including after a skipped cycle.
    path, config = signed_review(
        lambda p: p["conditions"].__setitem__("takeover_max_delta_rad", 0.001)
    )
    permit = admission.verify_review(path, config, scope="motion")
    permit.attach_monitor(Monitor())
    now = [1.0]
    robot = MemoryRobot(config, clock=lambda: now[0])
    robot.mode = "real"

    # Explicit bounded-send capability for this memory-only transport fixture.
    # The takeover test below must still reject before reaching this method.
    def send_before(target, snapshot, deadline):
        if time.monotonic() >= deadline:
            return False
        return robot.send(target, snapshot)

    robot.send_before = send_before
    engine = Engine(config, robot, clock=lambda: now[0], permit=permit)
    try:
        robot.update()
        engine.authorize_reviewed()
        engine.phase = "READY"
        engine.last_target = robot.q.copy()
        engine.last_cycle_time = now[0] - 0.03
        engine.core.events.append("policy")
        assert engine.cycle() is None
        assert engine.phase == "ACTIVE" and engine.takeover_pending
        assert robot.total_sent == engine.history_commits == 0
        assert engine.core.events == []
        # Only the target producer is a fixture. Check the actual production
        # takeover gate after the triggering event has already been consumed.
        target = robot.q.copy()
        target[20] += 0.2
        monkeypatch.setattr(engine.core, "candidate", lambda *a, **kw: (target, {}))
        now[0] += 0.02
        robot.update()
        assert engine.cycle() is None
        assert engine.phase == "FAULT"
        assert "takeover exceeds independently reviewed" in engine.reason
        assert engine.takeover_pending
        assert robot.total_sent == engine.history_commits == 0
        assert permit.revoked
    finally:
        engine.close()
