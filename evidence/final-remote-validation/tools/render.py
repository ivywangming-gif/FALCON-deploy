#!/usr/bin/env python3
"""Render immutable, full-length A/M evidence from recorded physical positions.

This is a standalone offline tool. It reads JSON/NPZ/YAML and uses MuJoCo only
to load the original scene, assign saved qpos, and call mj_forward. No controller,
deployment, DDS, SDK, policy inference, or physics integration is imported.
"""
from __future__ import annotations

import argparse
from bisect import bisect_right
from dataclasses import dataclass
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import subprocess

import numpy as np

WIDTH, HEIGHT, FPS = 1920, 1080, 30
PANEL_WIDTH, VIEW_HEIGHT, VIEW_TOP = 960, 720, 90
ROOT = Path(__file__).resolve().parents[3]


def json_file(path, default=None):
    path = Path(path)
    return json.loads(path.read_text()) if path.exists() else default


def trace(path, fields, kinds=None):
    """Retain only HUD data; production trace rows can be very large."""
    result = []
    path = Path(path)
    if not path.exists():
        return result
    with path.open() as stream:
        for number, line in enumerate(stream, 1):
            if not line.strip():
                continue
            try:
                row = json.loads(line)
            except ValueError as exc:
                raise ValueError(f"{path}:{number}: invalid JSON") from exc
            if kinds is None or row.get("kind") in kinds:
                result.append({key: row[key] for key in fields if key in row})
    return result


def timed(rows, key):
    rows = [row for row in rows if isinstance(row.get(key), (int, float))]
    rows.sort(key=lambda row: row[key])
    return rows, [row[key] for row in rows]


def latest(rows, times, at):
    index = bisect_right(times, at) - 1
    return rows[index] if index >= 0 else {}


def vector(value):
    if value is None:
        return []
    return np.asarray(value, dtype=float).reshape(-1).tolist()


def yaw(quaternion):
    w, x, y, z = quaternion
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def digest(path):
    result = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            result.update(chunk)
    return result.hexdigest()


@dataclass
class Sample:
    qpos: np.ndarray
    sample_time: float
    physics: dict
    control: dict
    transmitted: dict
    phase: str
    ended: bool
    status: str
    heading: float
    velocity: tuple


class Run:
    def __init__(self, path, variant):
        self.path = Path(path).resolve()
        self.variant = variant
        self.spec = json_file(self.path / "spec.json", {})
        self.summary = json_file(self.path / "summary.json", {})
        self.sim = json_file(self.path / "sim.json", self.summary.get("sim") or {})
        self.controller_summary = json_file(self.path / "A-control-summary.json", {})
        frame_path = self.path / "frames.npz"
        with np.load(frame_path, allow_pickle=False) as saved:
            self.times = np.asarray(saved["time"], dtype=float)
            self.qpos = np.asarray(saved["qpos"], dtype=float)
        if self.times.ndim != 1 or len(self.times) < 2:
            raise ValueError(f"{frame_path}: at least two recorded physical frames required")
        if self.qpos.ndim != 2 or len(self.qpos) != len(self.times):
            raise ValueError(f"{frame_path}: inconsistent time/qpos shape")
        if not np.isfinite(self.qpos).all() or not np.isfinite(self.times).all():
            raise ValueError(f"{frame_path}: nonfinite data")
        if np.any(np.diff(self.times) <= 0) or self.times[0] < 0:
            raise ValueError(f"{frame_path}: expected increasing nonnegative elapsed times")
        self.end = float(self.times[-1])
        self.initial_qpos = np.asarray(self.sim.get("initial_qpos", self.qpos[0]), dtype=float)
        if self.initial_qpos.shape != self.qpos[0].shape:
            raise ValueError(f"{self.path}: initial_qpos does not match saved qpos")
        self.headings = np.unwrap([yaw(row[3:7]) for row in self.qpos])
        self.yaw_rates = np.gradient(self.headings, self.times)
        self.physics, self.physics_times = timed(trace(self.path / "physics.jsonl",
            {"kind", "elapsed", "support", "support_kind", "qvel", "remote", "controller_stopped"},
            {"physics"}), "elapsed")
        if not self.physics:
            raise ValueError(f"{self.path}: no physics telemetry")
        self.remote, self.remote_times = timed(trace(self.path / "remote-tx.jsonl",
            {"kind", "elapsed", "keys", "axes", "enabled", "label", "count"}), "elapsed")
        schedule = json_file(self.path / "remote-schedule.json", self.spec.get("remote_events", []))
        if isinstance(schedule, dict):
            schedule = schedule.get("remote_events", schedule.get("events", schedule.get("rows", [])))
        self.schedule, self.schedule_times = timed(schedule, "at")
        if variant == "M":
            start_path = self.path / "control-start"
            if start_path.exists():
                self.start = float(start_path.read_text())
            else:
                # Same clock values are explicitly present in each physics row.
                row = trace(self.path / "physics.jsonl", {"time", "elapsed"}, {"physics"})[0]
                self.start = row["time"] - row["elapsed"]
            control = trace(self.path / "timing.jsonl", {"kind", "actual_start", "phase", "remote",
                "input_armed", "lin_vel_command", "ang_vel_command", "stand_command"}, {"timing"})
            for row in control:
                row["elapsed"] = row.get("actual_start", self.start) - self.start
            self.control, self.control_times = timed(control, "elapsed")
            phases = trace(self.path / "M-control.jsonl", {"kind", "time", "phase", "reason"},
                {"cycle", "fault"})
            for row in phases:
                if "time" in row:
                    row["elapsed"] = row["time"] - self.start
            self.phases, self.phase_times = timed(phases, "elapsed")
        else:
            self.start = None
            self.control, self.control_times = timed(trace(self.path / "A-control.jsonl",
                {"elapsed", "phase", "remote", "linear_velocity_command", "angular_velocity_command", "stand", "error"}), "elapsed")
            self.phases, self.phase_times = self.control, self.control_times
        if not self.control:
            raise ValueError(f"{self.path}: no {variant} control telemetry")
        result = (self.summary.get("controller") or {}).get("result") or {}
        failed = (self.summary.get("experiment_status") == "FAIL" or self.sim.get("fall")
            or self.sim.get("status") == "FAIL" or result.get("status") == "FAIL"
            or self.controller_summary.get("error"))
        self.end_status = "FAULT / END" if failed else "END"
        self.end_reason = str(result.get("reason") or self.controller_summary.get("error")
            or self.controller_summary.get("stop_reason") or ("fall detected" if self.sim.get("fall") else "recording ended"))

    def sample(self, elapsed):
        ended = elapsed > self.end + 1e-8
        at = min(elapsed, self.end)
        index = int(np.searchsorted(self.times, at, side="right")) - 1
        if index < 0:
            qpos, frame_time, heading, yaw_rate = self.initial_qpos, 0., yaw(self.initial_qpos[3:7]), 0.
        else:
            qpos, frame_time = self.qpos[index], float(self.times[index])
            heading, yaw_rate = yaw(qpos[3:7]), float(self.yaw_rates[index])
        physics = latest(self.physics, self.physics_times, frame_time)
        control = latest(self.control, self.control_times, at)
        phase_row = latest(self.phases, self.phase_times, at)
        phase = control.get("phase", phase_row.get("phase", "AWAITING FIRST CONTROL SAMPLE"))
        if phase_row.get("kind") == "fault":
            phase = "FAULT"
        transmitted = latest(self.remote, self.remote_times, at)
        schedule = latest(self.schedule, self.schedule_times, at)
        # Schedule is context only; TX/RX values always come from actual logs.
        transmitted = dict(transmitted)
        transmitted.setdefault("label", schedule.get("label", "no schedule label"))
        qvel = vector(physics.get("qvel"))
        if len(qvel) >= 3:
            vx, vy = qvel[:2]
            velocity = (math.cos(heading) * vx + math.sin(heading) * vy,
                -math.sin(heading) * vx + math.cos(heading) * vy, yaw_rate)
        else:
            velocity = (None, None, None)
        status = self.end_status + " — LAST FRAME FROZEN" if ended else "RECORDED PHYSICS"
        if not ended and physics.get("controller_stopped"):
            status = "CONTROLLER STOPPED — PHYSICS RECORDED"
        return Sample(qpos, frame_time, physics, control, transmitted, phase, ended,
            status, heading, velocity)

    def provenance(self):
        files = ["spec.json", "summary.json", "sim.json", "frames.npz", "physics.jsonl",
            "remote-tx.jsonl", "remote-schedule.json", "timing.jsonl", "M-control.jsonl",
            "A-control.jsonl", "A-control-summary.json", "control-start"]
        return {"run": str(self.path), "variant": self.variant,
            "recorded_interval_s": [float(self.times[0]), self.end],
            "physical_frames": len(self.times), "end_status": self.end_status,
            "end_reason": self.end_reason,
            "sources_sha256": {name: digest(self.path / name) for name in files if (self.path / name).exists()}}


class Scene:
    def __init__(self, path):
        os.environ.setdefault("MUJOCO_GL", "egl")
        import mujoco
        self.mujoco = mujoco
        self.model = mujoco.MjModel.from_xml_path(str(path))
        self.data = mujoco.MjData(self.model)
        self.model.vis.global_.offwidth = max(PANEL_WIDTH, self.model.vis.global_.offwidth)
        self.model.vis.global_.offheight = max(VIEW_HEIGHT, self.model.vis.global_.offheight)
        self.renderer = mujoco.Renderer(self.model, height=VIEW_HEIGHT, width=PANEL_WIDTH)
        self.camera = mujoco.MjvCamera()
        mujoco.mjv_defaultCamera(self.camera)
        self.camera.distance = 2.9
        self.camera.elevation = -12

    def picture(self, sample, view):
        if len(sample.qpos) != self.model.nq:
            raise ValueError(f"saved nq={len(sample.qpos)} differs from scene nq={self.model.nq}")
        self.data.qpos[:] = sample.qpos
        self.data.qvel[:] = 0
        self.mujoco.mj_forward(self.model, self.data)
        self.camera.lookat[:] = [sample.qpos[0], sample.qpos[1], max(.45, sample.qpos[2] - .04)]
        self.camera.azimuth = math.degrees(sample.heading) + (0 if view == "front" else 90)
        self.renderer.update_scene(self.data, camera=self.camera)
        return self.renderer.render()

    def close(self):
        self.renderer.close()


class Artwork:
    def __init__(self):
        from PIL import ImageFont
        self.font = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 21)
        self.small = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 17)
        self.bold = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 24)

    def fit(self, draw, value, x, y, max_width, fill, font=None):
        font = font or self.font
        text = str(value)
        if draw.textlength(text, font=font) > max_width:
            while text and draw.textlength(text + "…", font=font) > max_width:
                text = text[:-1]
            text += "…"
        draw.text((x, y), text, fill=fill, font=font)

    @staticmethod
    def signed(value):
        return "n/a" if value is None else f"{value:+.3f}"

    def remote_text(self, source, label):
        if not source or "keys" not in source:
            return f"{label}: no received sample"
        axes = vector(source.get("axes"))
        values = "/".join(f"{value:+.2f}" for value in axes)
        return f"{label} keys 0x{int(source['keys']):04x} | lx/ly/rx/ry [{values}]"

    def panel(self, image, x, run, sample, title, accent):
        from PIL import ImageDraw
        draw = ImageDraw.Draw(image)
        self.fit(draw, title, x + 24, 51, PANEL_WIDTH - 48, accent, self.bold)
        draw.rectangle((x, 810, x + PANEL_WIDTH, HEIGHT), fill=(12, 21, 34))
        draw.rectangle((x + 24, 824, x + 29, 850), fill=accent)
        self.fit(draw, f"{run.path.name} | {sample.status}", x + 42, 825,
            PANEL_WIDTH - 64, (255, 162, 113) if sample.ended else accent, self.font)
        support = sample.physics.get("support")
        support_text = "ON (fixture)" if support else "OFF" if support is False else "no sample"
        control = sample.control
        stand = control.get("stand", control.get("stand_command"))
        stand = vector(stand)
        mode = "stance" if stand and stand[0] == 0 else "walking" if stand else "unavailable"
        # Both preserved controllers use stand_command=0 for standing, 1 for walking.
        self.fit(draw, f"Phase {sample.phase} | support {support_text} | command mode {mode}",
            x + 24, 859, 912, (228, 235, 244))
        label = sample.transmitted.get("label", "")
        if sample.transmitted.get("kind") == "remote_suppressed":
            label += " | TX SUPPRESSED"
        self.fit(draw, label, x + 24, 889, 912, (180, 200, 224))
        self.fit(draw, self.remote_text(sample.transmitted, "TX"), x + 24, 919, 912, (211, 223, 239))
        self.fit(draw, self.remote_text(control.get("remote"), "RX"), x + 24, 949, 912, (211, 223, 239))
        lin = vector(control.get("lin_vel_command", control.get("linear_velocity_command")))
        ang = vector(control.get("ang_vel_command", control.get("angular_velocity_command")))
        target = [lin[0] if lin else None, lin[1] if len(lin) > 1 else None, ang[-1] if ang else None]
        self.fit(draw, "Target vx/vy/wz: " + " / ".join(self.signed(v) for v in target) + "  [m/s, m/s, rad/s]",
            x + 24, 979, 912, (239, 222, 160))
        self.fit(draw, "Actual vx/vy/wz: " + " / ".join(self.signed(v) for v in sample.velocity)
            + f" | heading {math.degrees(sample.heading):+.1f}°", x + 24, 1009, 912, (170, 231, 208))
        self.fit(draw, f"Base z {sample.qpos[2]:.3f} m | physical sample t={sample.sample_time:.3f} s | body vx/vy",
            x + 24, 1041, 912, (165, 183, 207), self.small)
        if sample.ended:
            draw.rectangle((x + 60, VIEW_TOP + 274, x + 900, VIEW_TOP + 397), fill=(85, 26, 28))
            self.fit(draw, run.end_status + " — LAST FRAME FROZEN", x + 86, VIEW_TOP + 294,
                788, (255, 236, 222), self.bold)
            self.fit(draw, f"Recording ended at {run.end:.3f}s | no continued physics", x + 86,
                VIEW_TOP + 336, 788, (246, 205, 191), self.font)
        draw.line((x, 46, x, HEIGHT), fill=(55, 73, 95), width=2)

    def compose(self, elapsed, mode, panels, movie_elapsed=None, section_label=None):
        from PIL import Image, ImageDraw
        image = Image.new("RGB", (WIDTH, HEIGHT), (8, 15, 26))
        for x, picture, _, _, _, _ in panels:
            image.paste(Image.fromarray(picture), (x, VIEW_TOP))
        draw = ImageDraw.Draw(image)
        title = "FALCON REMOTE CONTROL" if mode == "main" else "FALCON ORIGINAL vs MODIFIED"
        draw.text((24, 11), title, fill=(241, 246, 255), font=self.bold)
        draw.text((680, 18), "OFFLINE RECORDED QPOS REPLAY", fill=(160, 182, 210), font=self.small)
        clock = f"t={elapsed:07.3f}s   |   1× SPEED   |   30 FPS"
        if movie_elapsed is not None:
            clock = f"movie {movie_elapsed:07.3f}s | test {elapsed:07.3f}s | 1× | 30 FPS"
        draw.text((1130, 15), clock, fill=(179, 202, 229), font=self.font)
        for x, _, run, sample, title, accent in panels:
            self.panel(image, x, run, sample, title, accent)
        if section_label:
            draw.rectangle((0, VIEW_TOP, WIDTH, VIEW_TOP + 39), fill=(35, 47, 67))
            draw.text((24, VIEW_TOP + 6), section_label, fill=(250, 229, 181), font=self.font)
        return np.asarray(image)


def render_video(path, modified, original, scene, mode, artwork,
        pause_original=None, pause_modified=None):
    sections = [{"modified": modified, "original": original,
        "label": None if mode == "main" else "BASIC REMOTE CONTROL / CONTINUOUS RUN"}]
    if mode == "comparison" and pause_original is not None:
        sections.append({"modified": pause_modified, "original": pause_original,
            "label": "INDEPENDENT PAUSE TEST / NEW RUN — experiment time restarts explicitly"})
    # Include the exact final physical pose even when the last source sample is
    # between 30 Hz video ticks. The <=1 frame terminal hold is visibly marked.
    count = 0
    for section in sections:
        duration = section["modified"].end if mode == "main" else max(
            section["modified"].end, section["original"].end)
        section.update(duration=duration, frames=int(math.ceil(duration * FPS)) + 1,
            movie_start_frame=count)
        count += section["frames"]
    command = ["ffmpeg", "-nostdin", "-hide_banner", "-loglevel", "warning", "-n",
        "-f", "rawvideo", "-pixel_format", "rgb24", "-video_size", f"{WIDTH}x{HEIGHT}",
        "-framerate", str(FPS), "-i", "pipe:0", "-an", "-c:v", "libx264",
        "-preset", "veryfast", "-crf", "19", "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(path)]
    log_path = path.with_suffix(".ffmpeg.log")
    with log_path.open("x") as log:
        process = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=log, stderr=subprocess.STDOUT)
        try:
            for section in sections:
                section_m, section_a = section["modified"], section["original"]
                for local_index in range(section["frames"]):
                    elapsed = local_index / FPS
                    index = section["movie_start_frame"] + local_index
                    m = section_m.sample(elapsed)
                    if mode == "main":
                        panels = [(0, scene.picture(m, "front"), section_m, m, "MODIFIED · FRONT VIEW", (111, 211, 234)),
                            (960, scene.picture(m, "side"), section_m, m, "MODIFIED · SIDE VIEW", (111, 211, 234))]
                    else:
                        a = section_a.sample(elapsed)
                        panels = [(0, scene.picture(a, "front"), section_a, a, "ORIGINAL (A) · FRONT VIEW", (242, 183, 120)),
                            (960, scene.picture(m, "front"), section_m, m, "MODIFIED (M) · FRONT VIEW", (111, 211, 234))]
                    process.stdin.write(artwork.compose(elapsed, mode, panels,
                        movie_elapsed=index / FPS if mode == "comparison" else None,
                        section_label=section["label"]).tobytes())
                    if index % (FPS * 10) == 0:
                        print(json.dumps({"video": path.name, "frame": index, "frames": count,
                            "movie_elapsed_s": index / FPS, "test_elapsed_s": elapsed,
                            "section": section["label"]}), flush=True)
            process.stdin.close()
            if process.wait() != 0:
                raise RuntimeError(f"ffmpeg failed; see {log_path}")
        except BaseException:
            if process.stdin and not process.stdin.closed:
                process.stdin.close()
            if process.poll() is None:
                process.terminate()
                process.wait()
            raise
    return {"path": str(path), "sha256": digest(path), "width": WIDTH, "height": HEIGHT,
        "fps": FPS, "speed": 1, "frames": count, "duration_s": count / FPS,
        "last_display_movie_elapsed_s": (count - 1) / FPS,
        "mode": mode, "earlier_ended_behavior": "hold final recorded qpos, HUD and END/FAULT banner; never advance physics",
        "sections": [{"label": section["label"], "modified": str(section["modified"].path),
            "original": str(section["original"].path) if mode == "comparison" else None,
            "source_end_elapsed_s": section["duration"], "frames": section["frames"],
            "movie_interval_s": [section["movie_start_frame"] / FPS,
                (section["movie_start_frame"] + section["frames"]) / FPS]} for section in sections]}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--modified", required=True, type=Path)
    parser.add_argument("--original", required=True, type=Path)
    parser.add_argument("--pause-original", type=Path, help="append independent pause comparison; requires --pause-modified")
    parser.add_argument("--pause-modified", type=Path, help="append independent pause comparison; requires --pause-original")
    parser.add_argument("--out", required=True, type=Path, help="new directory; never overwrite existing output")
    parser.add_argument("--scene", type=Path)
    parser.add_argument("--check-only", action="store_true", help="validate recorded inputs and write manifest; do not load MuJoCo or render")
    args = parser.parse_args()
    if (args.pause_original is None) != (args.pause_modified is None):
        parser.error("--pause-original and --pause-modified must be supplied together")
    if args.out.exists():
        parser.error(f"output already exists: {args.out}")
    modified, original = Run(args.modified, "M"), Run(args.original, "A")
    pause_original = Run(args.pause_original, "A") if args.pause_original else None
    pause_modified = Run(args.pause_modified, "M") if args.pause_modified else None
    if args.scene:
        scene_path = args.scene.resolve()
    else:
        import yaml
        config = yaml.safe_load((ROOT / "sim2real/config/g1/g1_29dof_falcon.yaml").read_text())
        scene_path = (ROOT / "sim2real" / config["ROBOT_SCENE"]).resolve()
    if not scene_path.is_file():
        parser.error(f"scene does not exist: {scene_path}")
    manifest = {"method": "Recorded qpos held at latest sample, mj_forward only; no physics integration",
        "start_elapsed_s": 0, "width": WIDTH, "height": HEIGHT, "fps": FPS, "speed": 1,
        "sample_selection": "latest recorded physical sample at or before common elapsed time; initial_qpos before first sample",
        "velocity_method": "recorded free-base world linear qvel rotated into heading frame; yaw rate from gradient of unwrapped recorded heading vs recorded elapsed time",
        "target_method": "latest logged controller lin/ang commands; no stick-derived command substitution",
        "remote_method": "TX from publication log, RX from controller telemetry; schedule labels are context only",
        "replay_disclosure": "Offline recorded MuJoCo replay, not a camera capture or fresh policy/simulation run",
        "scene": str(scene_path), "scene_sha256": digest(scene_path),
        "renderer_source_sha256": digest(Path(__file__)), "modified": modified.provenance(),
        "original": original.provenance(), "check_only": args.check_only, "videos": []}
    if pause_original is not None:
        manifest["independent_pause_test"] = {"original": pause_original.provenance(),
            "modified": pause_modified.provenance(),
            "section_label": "INDEPENDENT PAUSE TEST / NEW RUN", "experiment_time_restarts": True}
    args.out.mkdir(parents=True, exist_ok=False)
    (args.out / "input-manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    if args.check_only:
        print(json.dumps({"input_validation": "PASS", "out": str(args.out.resolve()),
            "modified_end_s": modified.end, "original_end_s": original.end}), flush=True)
        return 0
    if not shutil.which("ffmpeg"):
        parser.error("ffmpeg is required")
    scene = Scene(scene_path)
    try:
        artwork = Artwork()
        for name, mode in [("FALCON_FINAL_REMOTE_CONTROL.mp4", "main"),
                ("FALCON_ORIGINAL_VS_MODIFIED.mp4", "comparison")]:
            manifest["videos"].append(render_video(args.out.resolve() / name,
                modified, original, scene, mode, artwork, pause_original, pause_modified))
            (args.out / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    finally:
        scene.close()
    print(json.dumps({"render": "COMPLETE", "out": str(args.out.resolve())}), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
