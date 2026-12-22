"""Runs Isaac Sim's Python on a scene manifest (isaac_scene.py). Isaac Sim is found through
FRCSIM_ISAAC_PYTHON, or D:/isaac-sim/.venv by default. Its first launch needs NVIDIA's EULA
accepted once by the user (run `isaacsim` from that venv and answer the prompt)."""

from __future__ import annotations

import os
import subprocess
from pathlib import Path

SCENE_SCRIPT = Path(__file__).with_name("isaac_scene.py")
DEFAULT_PYTHONS = [r"D:\isaac-sim\.venv\Scripts\python.exe", "/opt/isaac-sim/.venv/bin/python"]


def find_isaac_python() -> str | None:
    env = os.environ.get("FRCSIM_ISAAC_PYTHON")
    if env and Path(env).exists():
        return env
    return next((p for p in DEFAULT_PYTHONS if Path(p).exists()), None)


def render(manifest_path: Path, raw_dir: Path, start=0, stop=None, log=print, extra_args=()):
    exe = find_isaac_python()
    if not exe:
        raise RuntimeError("Isaac Sim Python not found: set FRCSIM_ISAAC_PYTHON")
    raw_dir = Path(raw_dir).resolve()
    raw_dir.mkdir(parents=True, exist_ok=True)
    args = [exe, str(SCENE_SCRIPT), "--manifest", str(Path(manifest_path).resolve()), "--out", str(raw_dir),
            "--start", str(start), *extra_args]
    if stop is not None:
        args += ["--stop", str(stop)]
    log(f"[frcsim] isaac: {exe}")
    proc = subprocess.Popen(args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                            text=True, errors="replace")
    tail = []
    for line in proc.stdout:
        line = line.rstrip()
        tail = (tail + [line])[-80:]
        if line.startswith("[frcsim]"):
            log(line)
    if proc.wait() != 0:
        raise RuntimeError("Isaac Sim render failed:\n" + "\n".join(tail))
