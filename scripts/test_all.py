#!/usr/bin/env python3
"""Serial fresh-process regression files for memory-constrained builders.

Repeated CasADi/Pinocchio solver allocations in the entire combined pytest job
can retain more memory than a 6 GiB VM. This launcher changes only test process
lifetime, retaining every collected test, failure, skip and original runtime gate.
"""

import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("pytest_args", nargs=argparse.REMAINDER)
    args = parser.parse_args()
    out = args.output_dir.resolve()
    out.mkdir(parents=True, exist_ok=False)
    extra = args.pytest_args[1:] if args.pytest_args[:1] == ["--"] else args.pytest_args
    if any(a.startswith(("--junitxml", "--basetemp")) for a in extra):
        parser.error("JUnit and temporary paths are managed per file")
    files = sorted(
        p
        for base in ("tests", "sim2real/round2/tests", "sdk_tests")
        for p in (ROOT / base).glob("test_*.py")
    )
    reports = []
    for index, path in enumerate(files):
        name = str(index).zfill(2) + "-" + path.stem
        junit = out / (name + ".xml")
        started = time.monotonic()
        with (out / (name + ".log")).open("x") as log:
            child = subprocess.run(
                [
                    sys.executable,
                    "-m",
                    "pytest",
                    str(path),
                    "-p",
                    "no:cacheprovider",
                    "--basetemp=" + str(out / (name + "-tmp")),
                    "--junitxml=" + str(junit),
                    *extra,
                ],
                cwd=ROOT,
                env={**os.environ, "PYTHONPATH": str(ROOT), "PYTHONNOUSERSITE": "1"},
                stdout=log,
                stderr=subprocess.STDOUT,
            )
        row = dict(
            file=str(path.relative_to(ROOT)),
            exitcode=child.returncode,
            elapsed_s=time.monotonic() - started,
            log=name + ".log",
            junit=name + ".xml",
        )
        if junit.exists():
            suites = ET.parse(junit).getroot()
            row["counts"] = {
                key: sum(int(s.get(key, 0)) for s in suites.iter("testsuite"))
                for key in ("tests", "failures", "errors", "skipped")
            }
        reports.append(row)
        print(json.dumps(row), flush=True)
    result = dict(
        status="PASS" if all(r["exitcode"] == 0 for r in reports) else "FAIL",
        serial_fresh_process_per_file=True,
        files=reports,
        counts={
            key: sum(r.get("counts", {}).get(key, 0) for r in reports)
            for key in ("tests", "failures", "errors", "skipped")
        },
    )
    (out / "summary.json").write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps({k: v for k, v in result.items() if k != "files"}), flush=True)
    return 0 if result["status"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
