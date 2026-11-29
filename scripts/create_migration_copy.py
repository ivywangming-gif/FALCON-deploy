#!/usr/bin/env python3
"""Copy portable source/resources, excluding installed environments/builds.

The destination must not exist. Reinstall there with scripts/bootstrap.sh, then
build_sdk.sh on Linux; copying a conda prefix is not a migration test.
"""

import argparse
from pathlib import Path
import shutil

ROOT = Path(__file__).resolve().parents[1]
EXCLUDED = {
    ".git",
    ".lima",
    ".venv",
    ".venv-linux",
    ".local",
    ".local-linux",
    ".cache",
    ".devtools",
    "build",
    "__pycache__",
    ".pytest_cache",
    ".ruff_cache",
    "evidence",
    "dist",
    "falcon_g1_deployment.egg-info",
}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("destination", type=Path)
    args = parser.parse_args()
    target = args.destination.expanduser().resolve()
    if target.exists() or target.is_relative_to(ROOT):
        parser.error("destination must be a new path outside this source tree")

    def ignore(_directory, names):
        return [
            name
            for name in names
            if name in EXCLUDED or name.endswith(".pyc") or name.startswith(".venv-")
        ]

    shutil.copytree(ROOT, target, ignore=ignore, symlinks=True)
    print(target)


if __name__ == "__main__":
    main()
