#!/usr/bin/env python3
"""Read-only install/ABI/resource inspection; never creates a DDS participant."""

import argparse
import hashlib
import importlib
import importlib.metadata
import importlib.util
import json
from pathlib import Path
import platform
import subprocess
import sys
import sysconfig

ROOT = Path(__file__).resolve().parents[1]
MODELS = {
    "sim2real/models/falcon/g1_29dof.onnx": "8ac8f51875b878a79d9b5782e702b66572697e204ed262e2002b55631f3105d0",
    "sim2real/models/falcon/t1_29dof.onnx": "164c0c483cce4134afc1aaced28ada8d1c1818d1fead9d3800dbb0cdc238ee21",
    "sim2real/models/dec_loco/g1_29dof.onnx": "ffea7587b53aecc6ea8a3fc48dcb575cc73f347be7e918cc4adf2b2501164a0e",
}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--require-native", action="store_true")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    sys.path.insert(0, str(ROOT))
    result = dict(
        project_root=str(ROOT),
        python=sys.executable,
        python_version=platform.python_version(),
        platform=platform.platform(),
        cpu=platform.machine(),
        python_abi=sysconfig.get_config_var("SOABI"),
        real_robot_authorized=False,
        communication_initialized=False,
        versions={},
        errors=[],
        models={},
    )
    for name in (
        "numpy",
        "PyYAML",
        "scipy",
        "onnxruntime",
        "casadi",
        "meshcat",
        "mujoco",
        "cryptography",
        "pybind11",
        "psutil",
        "threadpoolctl",
        "cyclonedds",
        "unitree_sdk2py",
    ):
        try:
            result["versions"][name] = importlib.metadata.version(name)
        except importlib.metadata.PackageNotFoundError:
            result["versions"][name] = "MISSING"
            if name not in ("cyclonedds", "unitree_sdk2py"):
                result["errors"].append(name + ": missing")
    if importlib.util.find_spec("unitree_sdk2py") is not None:
        try:
            from scripts.install_sdk_python_resources import verify_crc

            result["python_sdk_crc"] = verify_crc()
        except Exception as exc:
            result["errors"].append("Official Python SDK CRC resources: " + repr(exc))
    for relative, expected in MODELS.items():
        path = ROOT / relative
        actual = (
            hashlib.sha256(path.read_bytes()).hexdigest() if path.is_file() else None
        )
        result["models"][relative] = dict(
            sha256=actual, expected=expected, unchanged=actual == expected
        )
        if actual != expected:
            result["errors"].append("model missing or changed: " + relative)
    try:
        import pinocchio as pin
        import pinocchio.casadi as cpin
        import casadi

        assert pin.__version__ == "3.2.0" and casadi.__version__ == "3.6.7"
        result["versions"]["pinocchio"] = pin.__version__
        result["original_ik_casadi_bindings"] = hasattr(cpin, "Model")
    except Exception as exc:
        result["errors"].append("Original IK bindings: " + repr(exc))
    try:
        from sim2real.minimal.config import load_config

        config = load_config()
        result["resources"] = {
            key: config[key]
            for key in (
                "config_path",
                "model_path",
                "ASSET_FILE",
                "ASSET_ROOT",
                "ROBOT_SCENE",
            )
        }
    except Exception as exc:
        result["errors"].append("configuration/resources: " + repr(exc))
    native_spec = importlib.util.find_spec("falcon_sdk2_native")
    if native_spec:
        try:
            native = importlib.import_module("falcon_sdk2_native")
            result["native"] = dict(
                available=True,
                module=native_spec.origin,
                metadata=native.build_info() if hasattr(native, "build_info") else None,
                imported_without_construction=True,
            )
            if platform.system() == "Linux":
                linked = subprocess.run(
                    ["ldd", native_spec.origin],
                    capture_output=True,
                    text=True,
                    check=True,
                )
                result["native"]["ldd"] = linked.stdout
                if "not found" in linked.stdout:
                    raise RuntimeError("unresolved native shared libraries")
        except Exception as exc:
            result["native"] = dict(available=False, error=repr(exc))
            result["errors"].append("Native module: " + repr(exc))
    else:
        result["native"] = dict(
            available=False, supported_platform=platform.system() == "Linux"
        )
        if args.require_native:
            result["errors"].append(
                "falcon_sdk2_native: module not installed; run scripts/build_sdk.sh on Linux"
            )
    result["status"] = "PASS" if not result["errors"] else "FAIL"
    serialized = json.dumps(result, indent=2)
    print(serialized)
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(serialized + "\n")
    return 0 if result["status"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
