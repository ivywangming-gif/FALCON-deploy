"""Independent, signed laboratory admission, evaluated before any robot DDS object.

No signing key or authorization is shipped. Administrators install Ed25519 public
keys in /etc/falcon/trusted_reviewers.json (root owned, not group/world writable).
A signed file is evidence of an external review, never software qualification.
"""

from __future__ import annotations

import base64
import hashlib
import importlib.metadata
import importlib.util
import json
import math
import platform
import stat
import sysconfig
import time
from pathlib import Path

from sim2real.minimal.config import ROOT, sha256

TRUSTED_KEYS = Path("/etc/falcon/trusted_reviewers.json").resolve()
_SCOPES = frozenset(("connect", "readonly", "release", "motion"))
_HARDWARE = (
    "g1_29dof_edu_identity",
    "firmware_modes_verified",
    "sdk_abi_verified",
    "feedback_rate_verified",
    "command_rate_verified",
    "loss_behavior_verified",
    "remote_verified",
    "independent_estop",
    "fall_protection",
    "clear_test_area",
    "third_party_controllers_absent",
    "target_600s_accepted",
    "takeover_reviewed",
    "physical_limits_reviewed",
    "laboratory_human_approval",
    "transport_qos_verified",
    "policy_50hz_single_send_verified",
)
_SEAL = object()


def canonical(value):
    return json.dumps(
        value, sort_keys=True, separators=(",", ":"), allow_nan=False
    ).encode()


def deployment_digest():
    """Relocation independent digest of the production Python/native/config assets."""
    h = hashlib.sha256()
    for base in (
        ROOT / "sim2real",
        ROOT / "native",
        ROOT / "requirements",
        ROOT / "scripts",
        ROOT / "humanoidverse/data/robots/g1",
    ):
        for p in sorted(base.rglob("*")):
            if (
                not p.is_file()
                or p.suffix
                not in (
                    ".py",
                    ".cpp",
                    ".hpp",
                    ".h",
                    ".txt",
                    ".json",
                    ".yaml",
                    ".xml",
                    ".urdf",
                    ".lock",
                    ".sh",
                    ".toml",
                )
                or set(p.relative_to(ROOT).parts)
                & {
                    "round2",
                    "tests",
                    "__pycache__",
                    "evidence",
                    "validation",
                    "build",
                    "_deps",
                    "vendor",
                }
            ):
                continue
            h.update(str(p.relative_to(ROOT)).encode())
            h.update(p.read_bytes())
    for name in ("pyproject.toml", "setup.py"):
        p = ROOT / name
        if p.exists():
            h.update(name.encode())
            h.update(p.read_bytes())
    return h.hexdigest()


def environment_identity():
    machine_file = Path("/etc/machine-id")
    machine = (
        machine_file.read_text().strip() if machine_file.exists() else platform.node()
    )
    packages = {}
    for name in (
        "numpy",
        "onnxruntime",
        "casadi",
        "pin",
        "cryptography",
        "unitree_sdk2py",
        "cyclonedds",
    ):
        try:
            packages[name] = importlib.metadata.version(name)
        except importlib.metadata.PackageNotFoundError:
            packages[name] = None
    native = importlib.util.find_spec("falcon_sdk2_native")
    native_hash = (
        sha256(native.origin) if native is not None and native.origin else None
    )
    return dict(
        system=platform.system(),
        architecture=platform.machine(),
        python_abi=sysconfig.get_config_var("SOABI"),
        machine_sha256=hashlib.sha256(machine.encode()).hexdigest(),
        dependency_versions=packages,
        native_binary_sha256=native_hash,
    )


def protected_files():
    """Extra signed deployment inputs to watch outside the 50 Hz thread."""
    paths = [
        p
        for base in (ROOT / "native", ROOT / "requirements", ROOT / "scripts")
        for p in base.rglob("*")
        if p.is_file()
        and p.suffix
        in (".py", ".cpp", ".hpp", ".h", ".txt", ".json", ".lock", ".sh", ".toml")
        and not set(p.relative_to(ROOT).parts)
        & {"build", "_deps", "vendor", "__pycache__"}
    ]
    paths += [
        ROOT / name for name in ("pyproject.toml", "setup.py") if (ROOT / name).exists()
    ]
    native = importlib.util.find_spec("falcon_sdk2_native")
    if native is not None and native.origin:
        paths.append(Path(native.origin))
    return paths


def _read_trusted_keys():
    # Every directory in this fixed administrator path must have a trusted owner.
    for p in (TRUSTED_KEYS, *TRUSTED_KEYS.parents):
        info = p.lstat()
        if stat.S_ISLNK(info.st_mode) or info.st_uid != 0 or info.st_mode & 0o022:
            raise PermissionError("untrusted administrator key path: " + str(p))
    value = json.loads(TRUSTED_KEYS.read_text())
    if not isinstance(value, dict) or not value:
        raise PermissionError("administrator reviewer key store is empty")
    return value


class ReviewPermit:
    """Verified immutable review binding with latched expiry/file-change revocation."""

    def __init__(self, payload, review_file, review_digest, keys_digest, *, _seal=None):
        if _seal is not _SEAL:
            raise PermissionError(
                "permit must be created by signed review verification"
            )
        # JSON round trip detaches caller containers. Internal canonical data remains
        # immutable; property access returns a detached copy.
        self._payload = canonical(payload)
        self._value = json.loads(self._payload)
        self.review_file = Path(review_file)
        self._review_digest = review_digest
        self._keys_digest = keys_digest
        self._review_stat = self.review_file.stat()
        self._key_stat = TRUSTED_KEYS.stat()
        self.revoked = False
        self.reason = ""
        self._monitor = None

    @property
    def communication(self):
        return json.loads(self._payload)["communication"]

    @property
    def conditions(self):
        return json.loads(self._payload)["conditions"]

    def revoke(self, reason="authority revoked"):
        self.revoked = True
        self.reason = str(reason)

    def attach_monitor(self, monitor):
        if not callable(getattr(monitor, "check", None)):
            raise PermissionError("admission requires a live integrity monitor")
        # Startup only: close the verification -> monitor creation window before
        # any factory/enable call. No file I/O is performed by check().
        if (
            sha256(self.review_file) != self._review_digest
            or sha256(TRUSTED_KEYS) != self._keys_digest
        ):
            self.revoke("review or administrator trust changed during startup")
            raise PermissionError(self.reason)
        self._monitor = monitor

    def check(self, *, scope="connect"):
        try:
            if self.revoked or scope not in self._value["scopes"]:
                raise PermissionError(self.reason or "review does not grant " + scope)
            now = time.time()
            if not self._value["not_before"] <= now < self._value["expires_at"]:
                raise PermissionError("review expired or not yet valid")
            if scope in ("readonly", "release", "motion"):
                if self._monitor is None:
                    raise PermissionError("admission integrity monitor is absent")
                problem = self._monitor.check()
                if problem:
                    raise PermissionError("admission integrity: " + str(problem))
            # Full signatures/hashes are startup work. The production integrity
            # monitor watches review/trust files in its background thread.
            return True
        except Exception as exc:
            self.revoke(exc)
            raise PermissionError(str(exc)) from exc


def require_permit(permit, *, scope):
    if not isinstance(permit, ReviewPermit):
        raise PermissionError("verified independent laboratory review is required")
    return permit.check(scope=scope)


def verify_review(path, config, *, scope, communication=None):
    """Verify a laboratory supplied signed JSON envelope; never connects to DDS."""
    if not path:
        raise PermissionError(
            "no signed laboratory review; real connection is unauthorized"
        )
    path = Path(path).resolve()
    raw = path.read_bytes()
    if len(raw) > 65536:
        raise PermissionError("review file too large")
    envelope = json.loads(raw)
    if set(envelope) != {"key_id", "payload", "signature"}:
        raise PermissionError("invalid signed review envelope")
    keys = _read_trusted_keys()
    from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PublicKey

    key = Ed25519PublicKey.from_public_bytes(
        base64.b64decode(keys[envelope["key_id"]], validate=True)
    )
    p = envelope["payload"]
    key.verify(base64.b64decode(envelope["signature"], validate=True), canonical(p))
    required = {
        "schema",
        "review_id",
        "scopes",
        "not_before",
        "expires_at",
        "model_sha256",
        "config_sha256",
        "code_sha256",
        "environment",
        "communication",
        "conditions",
    }
    if (
        set(p) != required
        or p["schema"] != 1
        or not isinstance(p["review_id"], str)
        or not p["review_id"]
    ):
        raise PermissionError("invalid review schema")
    if (
        not isinstance(p["scopes"], list)
        or not p["scopes"]
        or not set(p["scopes"]) <= _SCOPES
        or "connect" not in p["scopes"]
    ):
        raise PermissionError("invalid review scopes")
    if set(p["scopes"]) & {"motion", "release"} and "readonly" not in p["scopes"]:
        raise PermissionError(
            "motion/release also require reviewed readonly ownership queries"
        )
    for field in ("not_before", "expires_at"):
        if type(p[field]) not in (int, float) or not math.isfinite(p[field]):
            raise PermissionError("invalid review time")
    if not 0 < p["expires_at"] - p["not_before"] <= 24 * 3600:
        raise PermissionError("review validity must be at most 24 hours")
    expected = dict(
        model_sha256=sha256(config["model_path"]),
        config_sha256=sha256(config["config_path"]),
        code_sha256=deployment_digest(),
        environment=environment_identity(),
    )
    if any(p[k] != v for k, v in expected.items()):
        raise PermissionError("review model/config/code/environment binding mismatch")
    c = p["communication"]
    if (
        not isinstance(c, dict)
        or set(c)
        != {"interface", "domain", "state_topic", "command_topic", "wireless_topic"}
        or not isinstance(c["interface"], str)
        or c["interface"] in ("", "lo", "lo0")
        or type(c["domain"]) is not int
        or c["domain"] != 0
        or c["state_topic"] != "rt/lowstate"
        or c["command_topic"] != "rt/lowcmd"
        or c["wireless_topic"] != "rt/wirelesscontroller"
    ):
        raise PermissionError(
            "review must explicitly bind standard robot communication"
        )
    if communication is not None and communication != c:
        raise PermissionError(
            "requested communication differs from reviewed communication"
        )
    conditions = p["conditions"]
    if not isinstance(conditions, dict):
        raise PermissionError("invalid hardware review conditions")
    if "motion" in p["scopes"]:
        if any(conditions.get(k) is not True for k in _HARDWARE):
            raise PermissionError("motion hardware review incomplete")
        limit = conditions.get("takeover_max_delta_rad")
        if (
            type(limit) not in (int, float)
            or not math.isfinite(limit)
            or not 0 < limit <= math.pi
        ):
            raise PermissionError("reviewed takeover maximum is required")
        if (
            conditions.get("writer_qos_profile")
            != "reliable0-volatile-keep1-resource1-lifespan20ms"
        ):
            raise PermissionError(
                "actual writer QoS profile must be independently reviewed"
            )
    if scope not in p["scopes"]:
        raise PermissionError("review does not grant " + scope)
    permit = ReviewPermit(
        p, path, hashlib.sha256(raw).hexdigest(), sha256(TRUSTED_KEYS), _seal=_SEAL
    )
    permit.check(scope="connect")
    return permit
