"""Unified FALCON entry: offline development and independently reviewed SDK deployment."""

import argparse
import json
import math
from pathlib import Path
import sys
import uuid

from .config import DEPLOY_ROOT, load_config
from .runner import readiness, run
from .supervisor import run_supervised


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "mode",
        nargs="?",
        default="self-check",
        choices=(
            "self-check",
            "dry-run",
            "sdk-test",
            "sim",
            "soak",
            "replay",
            "readiness",
            "real",
            "real-readonly",
        ),
    )
    parser.add_argument("--config")
    parser.add_argument(
        "--sdk-backend", choices=("cpp_sdk", "python_sdk"), default="cpp_sdk"
    )
    parser.add_argument(
        "--review-file",
        help="signed laboratory approval; trusted public keys are administrator installed",
    )
    parser.add_argument(
        "--release-control",
        action="store_true",
        help="explicitly request release only when independently reviewed release permission is present",
    )
    parser.add_argument("--seconds", type=float, default=24.0)
    parser.add_argument(
        "--reference", choices=("original", "fixed"), default="original"
    )
    parser.add_argument("--label", default=None)
    parser.add_argument("--pressure", action="store_true")
    parser.add_argument(
        "--keyboard",
        action="store_true",
        help="relay parent TTY single characters through the Engine input gate",
    )
    parser.add_argument(
        "--diagnostic-untrained",
        action="store_true",
        help="offline research of original height/waist controls beyond verified training ranges; all physical/time gates remain",
    )
    parser.add_argument(
        "--init-shape", choices=("linear", "smoothstep"), default="linear"
    )
    parser.add_argument("--rate-study", type=float, choices=(4.0,), default=None)
    parser.add_argument("--trace")
    parser.add_argument("--input-script")
    parser.add_argument("--output-dir", default=str(DEPLOY_ROOT / "round2/evidence"))
    args = parser.parse_args(argv)
    try:
        config = load_config(args.config)
        if args.mode in ("real", "real-readonly", "sdk-test"):
            if (
                args.reference != "original"
                or args.diagnostic_untrained
                or args.rate_study is not None
                or args.init_shape != "linear"
            ):
                raise ValueError(
                    "SDK production mode requires original algorithm and timing/physical gates"
                )
            from sim2real.deployment import run as run_deployment

            result = run_deployment(
                dict(
                    mode=args.mode,
                    config=str(config["config_path"]),
                    seconds=args.seconds,
                    backend=args.sdk_backend,
                    review_file=args.review_file,
                    release_control=args.release_control,
                    keyboard=args.keyboard,
                    input_script=None
                    if args.input_script is None
                    else str(Path(args.input_script).resolve()),
                    output_dir=str(Path(args.output_dir).resolve()),
                    label=args.label or args.mode + "-" + uuid.uuid4().hex[:10],
                )
            )
        elif args.mode == "readiness":
            result = readiness(config)
        elif args.mode in ("self-check", "dry-run"):
            result = run_supervised(
                "sim2real.minimal.runner",
                "self_check_worker",
                args=(str(config["config_path"]), args.reference),
            )
        elif args.mode == "replay":
            if not args.trace:
                raise ValueError("--trace is required")
            result = run_supervised(
                "sim2real.minimal.runner",
                "replay_worker",
                args=(str(Path(args.trace).resolve()), str(config["config_path"])),
            )
        else:
            if not math.isfinite(args.seconds) or args.seconds <= 0:
                raise ValueError("--seconds must be finite and positive")
            label = args.label or args.mode + "-" + uuid.uuid4().hex[:10]
            if not label.replace("-", "").replace("_", "").isalnum():
                raise ValueError("invalid evidence label")
            options = dict(
                mode=args.mode,
                config=str(config["config_path"]),
                seconds=args.seconds,
                reference=args.reference,
                label=label,
                pressure=args.pressure,
                keyboard=args.keyboard,
                diagnostic_untrained=args.diagnostic_untrained,
                init_shape=args.init_shape,
                rate_study=args.rate_study,
                input_script=None
                if args.input_script is None
                else str(Path(args.input_script).resolve()),
                output_dir=str(Path(args.output_dir).resolve()),
            )
            result = run(options)
            Path(options["output_dir"]).mkdir(parents=True, exist_ok=True)
            supervisor_path = Path(options["output_dir"]) / (label + ".supervisor.json")
            if supervisor_path.exists():
                raise FileExistsError("supervisor evidence label exists")
            supervisor_path.write_text(json.dumps(result, indent=2) + "\n")
        print(json.dumps(result, indent=2))
        return (
            0
            if result.get("status") in ("PASS", "COMPLETED")
            and (
                result.get("result") is None or result["result"].get("status") == "PASS"
            )
            else 1
        )
    except Exception as exc:
        print(
            json.dumps(
                dict(
                    status="FAIL",
                    error=f"{type(exc).__name__}: {exc}",
                    network_initialized=False,
                ),
                indent=2,
            ),
            file=sys.stderr,
        )
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
