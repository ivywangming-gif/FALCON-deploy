#!/usr/bin/env python3
"""Project-only dependency acquisition. No import from the deployment or DDS."""

import argparse
import hashlib
import json
import os
from pathlib import Path
import platform
import shutil
import subprocess
import tarfile
import tempfile
import urllib.request

ROOT = Path(__file__).resolve().parents[1]
SOURCES = {
    "unitree_sdk2": (
        "unitreerobotics/unitree_sdk2",
        "b7fec6020eb93d4c059a6edf19905e12a75a8d3d",
    ),
    "unitree_sdk2_python": (
        "unitreerobotics/unitree_sdk2_python",
        "814556d15970dd2ecf1c9984e845ca02ab07e206",
    ),
    "cyclonedds": (
        "eclipse-cyclonedds/cyclonedds",
        "9995905bce6c4cf9f740d6438bbf7fcfd1c83dfd",
    ),
}


def run(*args, **kwargs):
    print("+", " ".join(str(a) for a in args), flush=True)
    return subprocess.run([str(a) for a in args], check=True, **kwargs)


def download(url, path, expected=None):
    path.parent.mkdir(parents=True, exist_ok=True)
    if not path.exists():
        temporary = path.with_suffix(path.suffix + ".partial")
        with (
            urllib.request.urlopen(url, timeout=120) as src,
            temporary.open("wb") as dst,
        ):
            shutil.copyfileobj(src, dst)
        temporary.replace(path)
    actual = hashlib.sha256(path.read_bytes()).hexdigest()
    if expected and actual != expected:
        raise ValueError("SHA-256 mismatch: " + str(path))
    return actual


def platform_key():
    machine = platform.machine().lower()
    architecture = {
        "aarch64": "aarch64",
        "arm64": "aarch64",
        "x86_64": "64",
        "amd64": "64",
    }.get(machine)
    system = {"Darwin": "osx", "Linux": "linux"}.get(platform.system())
    if not architecture or not system:
        raise RuntimeError("Supported: macOS arm64/x86_64 or Linux aarch64/x86_64")
    return (
        system
        + "-"
        + ("arm64" if system == "osx" and architecture == "aarch64" else architecture)
    )


def extract_members(archive, destination, strip_root=False):
    """Extract regular files only, preserving mode; reject path/link traversal."""
    destination.mkdir(parents=True, exist_ok=True)
    with tarfile.open(archive) as package:
        for item in package:
            parts = Path(item.name).parts[1:] if strip_root else Path(item.name).parts
            if not parts:
                continue
            if ".." in parts or Path(*parts).is_absolute():
                raise ValueError("unsafe archive path")
            target = destination.joinpath(*parts)
            if item.isdir():
                target.mkdir(parents=True, exist_ok=True)
            elif item.isfile():
                target.parent.mkdir(parents=True, exist_ok=True)
                with package.extractfile(item) as src, target.open("wb") as dst:
                    shutil.copyfileobj(src, dst)
                target.chmod(item.mode & 0o777)
            elif item.issym() or item.islnk():
                # Pinned upstream source tarballs use no required symlinks.
                link = Path(item.linkname)
                if link.is_absolute() or ".." in link.parts:
                    raise ValueError("unsafe archive link")
                target.parent.mkdir(parents=True, exist_ok=True)
                target.symlink_to(item.linkname)


def fetch(name):
    repo, revision = SOURCES[name]
    target = ROOT / "third_party" / name
    if (target / ".git").is_dir() and len(revision) == 40:
        head = subprocess.check_output(
            ["git", "-C", str(target), "rev-parse", "HEAD"], text=True
        ).strip()
        dirty = subprocess.check_output(
            ["git", "-C", str(target), "status", "--porcelain", "--untracked-files=no"],
            text=True,
        )
        if head != revision or dirty:
            raise RuntimeError(
                "Existing SDK git revision/worktree mismatch: " + str(target)
            )
        paths = subprocess.check_output(
            ["git", "-C", str(target), "ls-files", "-z"]
        ).split(b"\0")
        files = {
            os.fsdecode(p): hashlib.sha256(
                (target / os.fsdecode(p)).read_bytes()
            ).hexdigest()
            for p in paths
            if p and (target / os.fsdecode(p)).is_file()
        }
        (target / ".falcon-source.json").write_text(
            json.dumps(
                dict(
                    repository="https://github.com/" + repo,
                    revision=revision,
                    files=files,
                ),
                indent=2,
            )
            + "\n"
        )
        print("verified git", name, revision, flush=True)
        return target
    marker = target / ".falcon-source.json"
    if marker.is_file():
        recorded = json.loads(marker.read_text())
        if (
            recorded.get("revision") == revision
            and recorded.get("repository") == "https://github.com/" + repo
        ):
            for relative, expected in recorded["files"].items():
                path = target / relative
                if (
                    not path.is_file()
                    or hashlib.sha256(path.read_bytes()).hexdigest() != expected
                ):
                    raise RuntimeError("SDK source changed: " + str(path))
            print("verified vendored", name, revision, flush=True)
            return target
    url = "https://codeload.github.com/" + repo + "/tar.gz/" + revision
    archive = ROOT / ".cache" / (name + "-" + revision + ".tar.gz")
    source_lock = json.loads((ROOT / "requirements/sdk-sources.lock.json").read_text())[
        name
    ]
    if source_lock["repository"] != repo or source_lock["commit"] != revision:
        raise RuntimeError("SDK source lock mismatch")
    archive_sha = download(url, archive, source_lock.get("archive_sha256"))
    target = ROOT / "third_party" / name
    marker = target / ".falcon-source.json"
    # Re-extract into a temporary directory, then verify every source file before
    # reusing an existing checkout. Never silently overwrite a modified SDK.
    with tempfile.TemporaryDirectory(prefix="falcon-source-") as tmp:
        staged = Path(tmp) / name
        extract_members(archive, staged, strip_root=True)
        files = {
            str(p.relative_to(staged)): hashlib.sha256(p.read_bytes()).hexdigest()
            for p in staged.rglob("*")
            if p.is_file()
        }
        if target.exists():
            for relative, expected in files.items():
                existing = target / relative
                if (
                    not existing.is_file()
                    or hashlib.sha256(existing.read_bytes()).hexdigest() != expected
                ):
                    raise RuntimeError(
                        "Existing SDK differs from fixed upstream: " + str(existing)
                    )
        else:
            shutil.copytree(staged, target, symlinks=True)
    marker.write_text(
        json.dumps(
            dict(
                repository="https://github.com/" + repo,
                revision=revision,
                archive_url=url,
                archive_sha256=archive_sha,
                files=files,
            ),
            indent=2,
        )
        + "\n"
    )
    print("verified", name, revision, archive_sha, flush=True)
    return target


def bootstrap(args):
    key = platform_key()
    manifest = json.loads((ROOT / "requirements/micromamba.json").read_text())
    mm = ROOT / ".devtools/micromamba" / key / "bin/micromamba"
    spec = manifest["platforms"][key]
    archive = (
        ROOT / ".cache" / ("micromamba-" + manifest["version"] + "-" + key + ".tar.bz2")
    )
    download(spec["url"], archive, spec["sha256"])
    if not mm.exists():
        extract_members(archive, mm.parents[1])
    env = Path(
        os.environ.get(
            "FALCON_ENV_PREFIX", os.environ.get("FALCON_ENV", ROOT / ".venv")
        )
    ).resolve()
    variables = {
        **os.environ,
        "MAMBA_ROOT_PREFIX": str(ROOT / ".cache/mamba"),
        "PYTHONNOUSERSITE": "1",
        "PYTHONDONTWRITEBYTECODE": "1",
    }
    lock = ROOT / "requirements" / ("conda-" + key + ".lock")
    py = env / "bin/python"
    specification = lock if lock.exists() else ROOT / "requirements/environment.yml"
    # Interrupted downloads can leave conda-meta/history before Python exists.
    # Reconcile the pinned conda specification on every invocation; history alone
    # is not proof of a complete installation. Repair a missing interpreter by
    # relinking the exact locked packages inside this project prefix only.
    conda_command = "install" if (env / "conda-meta/history").exists() else "create"
    repair = (
        ["--force-reinstall"] if conda_command == "install" and not py.is_file() else []
    )
    run(mm, conda_command, "-y", "-p", env, "-f", specification, *repair, env=variables)
    constraints = ROOT / "requirements/pip-constraints.lock"
    pinned = ["-c", constraints] if constraints.is_file() else []
    run(
        py,
        "-m",
        "pip",
        "install",
        *pinned,
        "-r",
        ROOT / "requirements/runtime.lock",
        "-r",
        ROOT / "requirements/build.lock",
        env=variables,
    )
    run(
        py,
        "-c",
        "import pinocchio, pinocchio.casadi, casadi; "
        'assert pinocchio.__version__=="3.2.0" and casadi.__version__=="3.6.7"',
        env=variables,
    )
    if not args.no_sdk:
        sdk_py = fetch("unitree_sdk2_python")
        cyclone = fetch("cyclonedds")
        prefix = (
            Path(os.environ.get("FALCON_LOCAL_PREFIX", ROOT / ".local")) / "cyclonedds"
        )
        build = ROOT / "build" / ("cyclonedds-" + key)
        cmake = env / "bin/cmake"
        run(
            cmake,
            "-S",
            cyclone,
            "-B",
            build,
            "-DCMAKE_BUILD_TYPE=Release",
            "-DCMAKE_INSTALL_PREFIX=" + str(prefix),
            "-DBUILD_EXAMPLES=OFF",
            "-DBUILD_TESTING=OFF",
            "-DBUILD_DDSPERF=OFF",
            "-DENABLE_SECURITY=OFF",
            "-DENABLE_SSL=OFF",
            env=variables,
        )
        run(
            cmake,
            "--build",
            build,
            "--parallel",
            os.environ.get("FALCON_BUILD_JOBS", "2"),
            env=variables,
        )
        run(cmake, "--install", build, env=variables)
        variables["CYCLONEDDS_HOME"] = str(prefix)
        run(
            py,
            "-m",
            "pip",
            "install",
            *pinned,
            "--no-cache-dir",
            "--no-binary=cyclonedds",
            "cyclonedds==0.10.2",
            env=variables,
        )
        run(py, "-m", "pip", "install", "--no-deps", sdk_py, env=variables)
        run(py, ROOT / "scripts/install_sdk_python_resources.py", env=variables)
    run(
        py,
        "-m",
        "pip",
        "install",
        "--no-deps",
        "--no-build-isolation",
        "-e",
        ROOT,
        env=variables,
    )
    # Export exact solved packages for each platform after the first successful solve.
    records = [json.loads(p.read_text()) for p in (env / "conda-meta").glob("*.json")]
    exported = ["# Exact official conda-forge package URLs and SHA-256.", "@EXPLICIT"]
    for record in sorted(records, key=lambda d: d["name"]):
        exported.append(record["url"] + "#" + record["sha256"])
    lock.write_text("\n".join(exported) + "\n")
    evidence = ROOT / "evidence/installation"
    evidence.mkdir(parents=True, exist_ok=True)
    freeze = subprocess.check_output(
        [str(py), "-m", "pip", "freeze", "--all"], env=variables, text=True
    )
    (evidence / ("pip-" + key + ".txt")).write_text(freeze)
    run(py, "-m", "pip", "check", env=variables)
    run(py, ROOT / "scripts/check_platform.py", env=variables)
    print("Installed project environment:", env)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("command", choices=["bootstrap", "fetch"])
    parser.add_argument("--only", choices=sorted(SOURCES))
    parser.add_argument(
        "--no-sdk", action="store_true", help="offline algorithm environment only"
    )
    args = parser.parse_args()
    if args.command == "fetch":
        for name in [args.only] if args.only else SOURCES:
            fetch(name)
    else:
        bootstrap(args)


if __name__ == "__main__":
    main()
