"""Strict, working-directory independent configuration for the G1 FALCON model."""

from __future__ import annotations

import copy
import hashlib
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[2]
DEPLOY_ROOT = ROOT / "sim2real"
DEFAULT_CONFIG = DEPLOY_ROOT / "config/g1/g1_29dof_falcon.yaml"
MODEL_SHA256 = "8ac8f51875b878a79d9b5782e702b66572697e204ed262e2002b55631f3105d0"
JOINT_NAMES = (
    "left_hip_pitch",
    "left_hip_roll",
    "left_hip_yaw",
    "left_knee",
    "left_ankle_pitch",
    "left_ankle_roll",
    "right_hip_pitch",
    "right_hip_roll",
    "right_hip_yaw",
    "right_knee",
    "right_ankle_pitch",
    "right_ankle_roll",
    "waist_yaw",
    "waist_roll",
    "waist_pitch",
    "left_shoulder_pitch",
    "left_shoulder_roll",
    "left_shoulder_yaw",
    "left_elbow",
    "left_wrist_roll",
    "left_wrist_pitch",
    "left_wrist_yaw",
    "right_shoulder_pitch",
    "right_shoulder_roll",
    "right_shoulder_yaw",
    "right_elbow",
    "right_wrist_roll",
    "right_wrist_pitch",
    "right_wrist_yaw",
)
JOINT_NAMES = tuple(n + "_joint" for n in JOINT_NAMES)
OBS_DIMS = dict(
    actions=29,
    base_ang_vel=3,
    command_ang_vel=1,
    command_base_height=1,
    command_lin_vel=2,
    command_stand=1,
    command_waist_dofs=3,
    dof_pos=29,
    dof_vel=29,
    projected_gravity=3,
    ref_upper_dof_pos=14,
)


class ConfigError(ValueError):
    pass


class UniqueLoader(yaml.SafeLoader):
    """Reject ambiguous YAML instead of silently accepting the last key."""


def _mapping(loader, node, deep=False):
    result = {}
    for k, v in node.value:
        key = loader.construct_object(k, deep=deep)
        if key in result:
            raise ConfigError(f"duplicate YAML key: {key}")
        result[key] = loader.construct_object(v, deep=deep)
    return result


UniqueLoader.add_constructor(yaml.resolver.BaseResolver.DEFAULT_MAPPING_TAG, _mapping)


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def _finite_tree(value):
    if isinstance(value, dict):
        for v in value.values():
            _finite_tree(v)
    elif isinstance(value, (list, tuple)):
        for v in value:
            _finite_tree(v)
    elif isinstance(value, float) and not math.isfinite(value):
        raise ConfigError("non-finite configuration value")


def vector(config, name, size=29, positive=False, nonnegative=False):
    raw = config.get(name)
    if (
        not isinstance(raw, list)
        or len(raw) != size
        or any(isinstance(v, bool) or not isinstance(v, (int, float)) for v in raw)
    ):
        raise ConfigError(f"{name}: expected {size} numeric values")
    arr = np.asarray(raw, dtype=np.float64)
    if (
        not np.isfinite(arr).all()
        or (positive and (arr <= 0).any())
        or (nonnegative and (arr < 0).any())
    ):
        raise ConfigError(f"{name}: invalid values")
    return arr


def validate(config):
    c = copy.deepcopy(config)
    _finite_tree(c)
    contract_path = Path(__file__).with_name("trained_contract.json")
    if (
        sha256(contract_path)
        != "e0091d1de9b2185df3e349b82cfa9165d73fff4273301989b3a5dd03e3a23f70"
    ):
        raise ConfigError("trained contract was modified")
    contract = json.loads(contract_path.read_text())
    for key, expected in contract.items():
        if c.get(key) != expected:
            raise ConfigError(f"{key} differs from preserved original contract")
    if c.get("ROBOT_TYPE") != "g1_29dof" or c.get("SDK_TYPE") != "unitree":
        raise ConfigError("this validated entry supports Unitree G1 29DoF FALCON only")
    modes = c.get("UNITREE_LEGGED_CONST")
    if (
        not isinstance(modes, dict)
        or type(modes.get("MODE_MACHINE")) is not int
        or not 0 <= modes["MODE_MACHINE"] <= 255
    ):
        raise ConfigError("MODE_MACHINE must be an integer from 0 to 255")
    if type(modes.get("MODE_PR")) is not int or modes["MODE_PR"] != 0:
        raise ConfigError("FALCON requires MODE_PR = 0 (PR)")
    if any(
        type(c.get(n)) is not int or c[n] != v
        for n, v in (
            ("NUM_MOTORS", 29),
            ("NUM_JOINTS", 29),
            ("NUM_UPPER_BODY_JOINTS", 14),
        )
    ):
        raise ConfigError("invalid joint counts")
    if tuple(c.get("dof_names", [])) != JOINT_NAMES:
        raise ConfigError("joint order differs from trained G1/SDK order")
    if (
        tuple(c.get("dof_names_lower_body", [])) != JOINT_NAMES[:15]
        or tuple(c.get("dof_names_upper_body", [])) != JOINT_NAMES[15:]
    ):
        raise ConfigError("upper/lower body partition mismatch")
    if c.get("WeakMotorJointIndex") != {name: i for i, name in enumerate(JOINT_NAMES)}:
        raise ConfigError("joint index names/values mismatch")
    # Actual G1 mapping is identity. Do not accept an arbitrary permutation merely
    # because its length is correct; state, training, and actuator order must agree.
    for key in ("JOINT2MOTOR", "MOTOR2JOINT"):
        if c.get(key) != list(range(29)) or any(type(i) is not int for i in c[key]):
            raise ConfigError(f"{key}: expected verified identity mapping")
    lo = vector(c, "motor_pos_lower_limit_list")
    hi = vector(c, "motor_pos_upper_limit_list")
    q = vector(c, "DEFAULT_DOF_ANGLES")
    if (lo >= hi).any() or (q < lo).any() or (q > hi).any():
        raise ConfigError("invalid limits or default pose")
    for key in ("MOTOR_KP", "MOTOR_KD", "JOINT_KP", "JOINT_KD"):
        vector(c, key, nonnegative=True)
    if c["MOTOR_KP"] != c["JOINT_KP"] or c["MOTOR_KD"] != c["JOINT_KD"]:
        raise ConfigError("identity mapping gains disagree")
    if vector(c, "DEFAULT_MOTOR_ANGLES").tolist() != q.tolist():
        raise ConfigError("default joint/motor poses disagree")
    for key in ("motor_vel_limit_list", "motor_effort_limit_list"):
        vector(c, key, positive=True)
    if c.get("obs_dict") != {"actor_obs": c.get("obs_dict", {}).get("actor_obs")}:
        raise ConfigError("only actor_obs supported")
    names = c.get("obs_dict", {}).get("actor_obs", [])
    if len(names) != len(OBS_DIMS) or set(names) != set(OBS_DIMS):
        raise ConfigError("observation fields mismatch")
    if any(
        type(c.get("obs_dims", {}).get(n)) is not int or c["obs_dims"][n] != d
        for n, d in OBS_DIMS.items()
    ):
        raise ConfigError("observation dimensions mismatch")
    expected_scales = dict.fromkeys(OBS_DIMS, 1.0)
    expected_scales.update(base_ang_vel=0.25, command_base_height=2.0, dof_vel=0.05)
    if any(
        isinstance(c.get("obs_scales", {}).get(n), bool)
        or c.get("obs_scales", {}).get(n) != s
        for n, s in expected_scales.items()
    ):
        raise ConfigError("observation scales differ from original")
    if c.get("history_length_dict") != {"actor_obs": 5}:
        raise ConfigError("history must be five 115-dimensional frames")
    if c.get("rl_rate", 50) != 50 or c.get("policy_action_scale", 0.25) != 0.25:
        raise ConfigError("trained timing/action scale must remain 50Hz / 0.25")
    if c.get("residual_upper_body_action") is not True:
        raise ConfigError("FALCON requires original residual upper-body calculation")
    for key in ("SIMULATE_DT", "VIEWER_DT", "GAIT_PERIOD", "DESIRED_BASE_HEIGHT"):
        if (
            isinstance(c.get(key), bool)
            or not isinstance(c.get(key), (int, float))
            or c[key] <= 0
        ):
            raise ConfigError(f"invalid {key}")
    return c


def load_config(path=None):
    path = Path(path).expanduser().resolve() if path else DEFAULT_CONFIG
    config_bytes = path.read_bytes()
    raw = yaml.load(config_bytes, Loader=UniqueLoader)
    if not isinstance(raw, dict):
        raise ConfigError("configuration must be a mapping")
    c = validate(raw)
    for key in ("model_path", "ROBOT_SCENE", "ASSET_FILE", "ASSET_ROOT"):
        if not isinstance(c.get(key), str):
            raise ConfigError(f"missing path {key}")
        p = Path(c[key]).expanduser()
        # Original YAML paths are explicitly relative to sim2real, not cwd.
        c[key] = str((p if p.is_absolute() else DEPLOY_ROOT / p).resolve())
        if not Path(c[key]).exists():
            raise ConfigError(f"{key} does not exist: {c[key]}")
    urdf = ET.parse(c["ASSET_FILE"])
    movable = [
        j.attrib["name"] for j in urdf.findall("joint") if j.attrib["type"] != "fixed"
    ]
    if movable != list(JOINT_NAMES):
        raise ConfigError("URDF movable-joint order mismatch")
    if sha256(c["model_path"]) != MODEL_SHA256:
        raise ConfigError("FALCON ONNX SHA-256 mismatch")
    c["config_sha256"] = hashlib.sha256(config_bytes).hexdigest()
    c["config_path"] = str(path)
    return c


def code_digest():
    """Bind review records to all deployment source/config/assets, excluding evidence."""
    digest = hashlib.sha256()
    paths = sorted(
        p
        for base in (ROOT / "sim2real", ROOT / "humanoidverse/data/robots/g1")
        for p in base.rglob("*")
        if p.is_file()
        and p.suffix in (".py", ".yaml", ".xml", ".urdf", ".json")
        and "__pycache__" not in p.parts
        and "validation" not in p.parts
        and "tests" not in p.parts
        and "round2" not in p.parts
        and "docs" not in p.parts
    )
    for p in paths:
        digest.update(str(p.relative_to(ROOT)).encode())
        digest.update(p.read_bytes())
    return digest.hexdigest()


def provenance(config):
    return dict(
        code_sha256=code_digest(),
        config_sha256=sha256(config["config_path"]),
        model_sha256=sha256(config["model_path"]),
        config_path=config["config_path"],
    )


def write_provenance(config, path):
    Path(path).write_text(json.dumps(provenance(config), indent=2) + "\n")
