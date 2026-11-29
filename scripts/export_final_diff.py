#!/usr/bin/env python3
"""Export reviewable text changes against an explicitly supplied source baseline.

This offline review utility never imports a runtime SDK. Environments, builds,
VM files, generated evidence and downloaded upstream source trees are excluded.
Binary assets are hashed in the JSON manifest, never embedded in a text patch.
"""

import argparse
import difflib
import hashlib
import json
import os
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
EXCLUDED = {
    ".git",
    ".lima",
    ".venv",
    ".local",
    ".cache",
    ".devtools",
    "build",
    "dist",
    "__pycache__",
    ".pytest_cache",
    ".ruff_cache",
    "evidence",
    "vendor",
    "reference",
    "stages",
    "references",
    "third_party",
    "outputs",
    "logs",
}


def inventory(root):
    files = {}
    for directory, names, filenames in os.walk(root):
        names[:] = sorted(
            n
            for n in names
            if n not in EXCLUDED
            and not n.startswith((".venv-", ".local-"))
            and not n.endswith(".egg-info")
        )
        for name in sorted(filenames):
            path = Path(directory) / name
            if path.is_symlink() or path.suffix in (".pyc", ".log"):
                continue
            files[str(path.relative_to(root))] = path
    return files


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--baseline", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    old = inventory(args.baseline.resolve())
    new = inventory(ROOT)
    changes, patches = [], []
    for name in sorted(old.keys() | new.keys()):
        a = old[name].read_bytes() if name in old else b""
        b = new[name].read_bytes() if name in new else b""
        if a == b and (name in old) == (name in new):
            continue
        item = dict(
            path=name,
            status="modified"
            if name in old and name in new
            else "added"
            if name in new
            else "omitted",
            before_sha256=hashlib.sha256(a).hexdigest() if name in old else None,
            after_sha256=hashlib.sha256(b).hexdigest() if name in new else None,
        )
        try:
            if b"\0" in a or b"\0" in b:
                raise UnicodeError("binary")
            for line in difflib.unified_diff(
                a.decode().splitlines(keepends=True),
                b.decode().splitlines(keepends=True),
                fromfile="a/" + name if name in old else "/dev/null",
                tofile="b/" + name if name in new else "/dev/null",
            ):
                patches.append(line)
                if not line.endswith("\n"):
                    patches.append("\n\\ No newline at end of file\n")
            item["text_diff"] = True
        except UnicodeError:
            item["text_diff"] = False
        changes.append(item)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text("".join(patches))
    manifest = dict(
        baseline=str(args.baseline.resolve()),
        final=str(ROOT),
        excluded=sorted(EXCLUDED),
        changes=changes,
        patch_sha256=hashlib.sha256(args.output.read_bytes()).hexdigest(),
    )
    args.output.with_suffix(".json").write_text(json.dumps(manifest, indent=2) + "\n")
    print(
        json.dumps(
            dict(
                files_changed=len(changes),
                patch=str(args.output),
                sha256=manifest["patch_sha256"],
            )
        )
    )


if __name__ == "__main__":
    main()
