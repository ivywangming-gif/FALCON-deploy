#!/usr/bin/env python3
"""Install omitted official SDK package data into a project environment only.

Upstream setup.py at the fixed commit omits utils/lib/*.so. These are unmodified
binary resources distributed in that same official source archive. No SDK Python
code, system packages or DDS participant is modified/initialized by this helper.
"""

from __future__ import annotations

import argparse
import hashlib
import importlib.util
import json
from pathlib import Path
import platform
import shutil
import struct
import sys

ROOT = Path(__file__).resolve().parents[1]
COMMIT = "814556d15970dd2ecf1c9984e845ca02ab07e206"
BINARIES = {
    "crc_aarch64.so": (
        183,
        "a4db103653db78540d141ff4dc55216b83e5298280e639b2ad54a84ac2fae9a5",
    ),
    "crc_amd64.so": (
        62,
        "b136a91a7e99c5cf914f465e131f63c897a17107939184a6f85d1a57cf315ade",
    ),
}


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def verify_crc():
    """Actual SDK CRC constructor/native call, independently checked; no DDS."""
    from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
    from unitree_sdk2py.utils.crc import CRC

    message = unitree_hg_msg_dds__LowCmd_()
    message.mode_machine = 5
    message.mode_pr = 0
    data = bytearray(struct.pack("<BB2x", message.mode_pr, message.mode_machine))
    for i, motor in enumerate(message.motor_cmd):
        motor.mode = 1 if i < 29 else 0
        motor.q = (i + 1) / 1000 if i < 29 else 0.0
        motor.dq = motor.tau = 0.0
        motor.kp = 40.0 if i < 29 else 0.0
        motor.kd = 1.0 if i < 29 else 0.0
        motor.reserve = 0
        data.extend(
            struct.pack(
                "<B3x5fI",
                motor.mode,
                motor.q,
                motor.dq,
                motor.tau,
                motor.kp,
                motor.kd,
                motor.reserve,
            )
        )
    message.reserve[:] = [0] * 4
    message.crc = 0
    data.extend(struct.pack("<5I", *message.reserve, message.crc))
    expected = 0xFFFFFFFF
    for (word,) in struct.iter_unpack("<I", data[:-4]):
        expected ^= word
        for _ in range(32):
            expected = (
                (expected << 1) ^ (0x04C11DB7 if expected & 0x80000000 else 0)
            ) & 0xFFFFFFFF
    crc = CRC()
    actual = crc.Crc(message)
    if actual != expected:
        raise RuntimeError(
            f"Official SDK CRC differs from independent HG reference: {actual} != {expected}"
        )
    library = getattr(getattr(crc, "crc_lib", None), "_name", None)
    return dict(
        status="PASS",
        platform=platform.system(),
        machine=platform.machine(),
        crc=actual,
        independent_crc=expected,
        native_library=library,
        native_library_sha256=sha(library) if library else None,
        hg_slots=len(message.motor_cmd),
        distinct_active_values=29,
        dds_participant_initialized=False,
    )


def install():
    prefix = Path(sys.prefix).resolve()
    if not prefix.is_relative_to(ROOT) or prefix == ROOT:
        raise PermissionError(
            "Use a Python environment inside this project; system prefixes are forbidden"
        )
    source = ROOT / "third_party/unitree_sdk2_python"
    lock = json.loads((ROOT / "requirements/sdk-sources.lock.json").read_text())
    manifest = json.loads((source / ".falcon-source.json").read_text())
    if (
        lock["unitree_sdk2_python"]["commit"] != COMMIT
        or manifest["revision"] != COMMIT
    ):
        raise RuntimeError("Official Python SDK source commit mismatch")
    spec = importlib.util.find_spec("unitree_sdk2py")
    if spec is None or not spec.submodule_search_locations:
        raise RuntimeError(
            "Install fixed unitree_sdk2py first via scripts/bootstrap.sh"
        )
    package = Path(next(iter(spec.submodule_search_locations))).resolve()
    if not package.is_relative_to(prefix):
        raise PermissionError(
            "Refusing to modify SDK outside the current project Python prefix"
        )
    installed = []
    for filename, (machine, expected) in BINARIES.items():
        relative = "unitree_sdk2py/utils/lib/" + filename
        original = source / relative
        data = original.read_bytes()
        if sha(original) != expected or manifest["files"].get(relative) != expected:
            raise RuntimeError("Official SDK CRC binary SHA-256 mismatch: " + filename)
        if (
            data[:6] != b"\x7fELF\x02\x01"
            or struct.unpack_from("<H", data, 18)[0] != machine
        ):
            raise RuntimeError(
                "Official SDK CRC binary ELF architecture mismatch: " + filename
            )
        target = package / "utils/lib" / filename
        target.parent.mkdir(parents=True, exist_ok=True)
        if not target.exists() or sha(target) != expected:
            temporary = target.with_suffix(".so.partial")
            shutil.copyfile(original, temporary)
            temporary.chmod(0o644)
            temporary.replace(target)
        if sha(target) != expected:
            raise RuntimeError("Installed official SDK CRC resource hash mismatch")
        installed.append(
            dict(
                path=str(target),
                filename=filename,
                elf_machine=machine,
                sha256=expected,
            )
        )
    if platform.system() == "Linux" and platform.machine() not in ("aarch64", "x86_64"):
        raise RuntimeError("Official SDK CRC supports Linux aarch64 or x86_64 only")
    return dict(
        status="PASS",
        source_repository="https://github.com/unitreerobotics/unitree_sdk2_python",
        source_commit=COMMIT,
        prefix=str(prefix),
        installed=installed,
        verification=verify_crc(),
        upstream_python_code_modified=False,
        system_site_packages_modified=False,
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    result = install()
    serialized = json.dumps(result, indent=2)
    print(serialized)
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(serialized + "\n")


if __name__ == "__main__":
    main()
