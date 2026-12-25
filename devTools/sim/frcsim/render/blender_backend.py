"""Runs Blender headless on a scene manifest (blender_scene.py inside Blender's own Python)."""

from __future__ import annotations

import glob
import os
import shutil
import subprocess
from pathlib import Path

SCENE_SCRIPT = Path(__file__).with_name("blender_scene.py")


def find_blender() -> str | None:
    env = os.environ.get("FRCSIM_BLENDER")
    if env and Path(env).exists():
        return env
    exe = shutil.which("blender")
    if exe:
        return exe
    candidates = sorted(glob.glob(r"C:\Program Files\Blender Foundation\Blender*\blender.exe"), reverse=True)
    candidates += sorted(glob.glob("/Applications/Blender.app/Contents/MacOS/Blender"))
    candidates += sorted(glob.glob("/opt/blender*/blender"), reverse=True)
    return candidates[0] if candidates else None


def blender_version(exe=None) -> str:
    exe = exe or find_blender()
    if not exe:
        return "not found"
    r = subprocess.run([exe, "--version"], capture_output=True, text=True, timeout=120)
    return r.stdout.splitlines()[0].strip() if r.stdout else "unknown"


def _bake_cad(manifest_path: Path, log=print):
    """Blender can't apply the Isaac scene's render-time CAD edits, so they're baked into a
    self-contained USD first (frcsim.cadbake) and its path put in the manifest."""
    import json

    man = json.loads(manifest_path.read_text(encoding="utf-8"))
    cad = man.get("field", {}).get("cad")
    if not cad or cad.get("blender_usd"):
        return
    from .. import cadbake

    cad["blender_usd"] = str(cadbake.bake(cad, log=log))
    manifest_path.write_text(json.dumps(man), encoding="utf-8")


def render(manifest_path: Path, raw_dir: Path, start=0, stop=None, save_blend=None, log=print):
    exe = find_blender()
    if not exe:
        raise RuntimeError("Blender not found: install it or set FRCSIM_BLENDER to blender(.exe)")
    raw_dir = Path(raw_dir).resolve()
    manifest_path = Path(manifest_path).resolve()
    raw_dir.mkdir(parents=True, exist_ok=True)
    _bake_cad(manifest_path, log)
    args = [exe, "-b", "--factory-startup", "--python-exit-code", "1", "--python", str(SCENE_SCRIPT), "--",
            "--manifest", str(manifest_path), "--out", str(raw_dir), "--start", str(start)]
    if stop is not None:
        args += ["--stop", str(stop)]
    if save_blend:
        args += ["--save-blend", str(save_blend)]
    log(f"[frcsim] blender: {exe}")
    proc = subprocess.Popen(args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, errors="replace")
    tail = []
    for line in proc.stdout:
        line = line.rstrip()
        tail = (tail + [line])[-60:]
        if line.startswith("[frcsim]"):
            log(line)
    if proc.wait() != 0:
        raise RuntimeError("Blender render failed:\n" + "\n".join(tail))
