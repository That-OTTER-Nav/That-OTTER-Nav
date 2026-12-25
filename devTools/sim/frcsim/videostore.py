"""Lossless video storage for rendered camera streams.

A dataset's frames (mav0/camN/data/<t_ns>.png) are packed into one intra-only, lossless H.264
video per camera, mav0/camN/data.mp4, so every frame decodes on its own:
  - mono cameras: 8-bit 4:0:0 gray (libx264, qp 0); ffmpeg's decoder reports it as yuvj420p;
  - color cameras: RGB (libx264rgb, qp 0), decoded as gbrp.
The pack is verified frame by frame against the PNGs (framemd5) before the PNGs are deleted, so
the video holds exactly the rendered pixels. mav0/camN/data.csv is unchanged and stays
authoritative for timestamps; the k-th row is the k-th video frame. `unpack` restores the EuRoC
PNG layout.

Why H.264 in MP4 and not FFV1 in Matroska: FFV1 color decodes as bgr0, which VLC 3's default
Direct3D 11 output draws with its channels shifted (a strong yellow cast), and OpenCV seeks H.264
exactly only in MP4. Sizes are within 3% of FFV1 (2023 color 1143 vs 1154 MB per camera, 2025
color 498 vs 487 MB, 2022 mono +3%). 16-bit frames, which x264 can't hold, fall back to FFV1
in data.mkv; older datasets packed as FFV1 data.mkv are still read.
"""

from __future__ import annotations

import shutil
import subprocess
import tempfile
from pathlib import Path

import numpy as np

VIDEO = "data.mp4"          # H.264 lossless: 4:0:0 gray for mono, RGB for color
VIDEO_FFV1 = "data.mkv"     # FFV1: 16-bit frames, and datasets packed before the switch
VIDEOS = (VIDEO, VIDEO_FFV1)
_GRAY8 = ("gray",)
_RGB8 = ("rgb24", "bgr24")


def video_path(cam_dir: Path) -> Path | None:
    """The camera's packed video, or None when it has none."""
    for name in VIDEOS:
        if (Path(cam_dir) / name).exists():
            return Path(cam_dir) / name
    return None


def _ffmpeg():
    exe = shutil.which("ffmpeg")
    if exe is None:
        raise RuntimeError("ffmpeg is not on PATH (needed for lossless video storage)")
    return exe


def _frames(cam_dir: Path) -> list[str]:
    rows = (cam_dir / "data.csv").read_text(encoding="utf-8").splitlines()
    return [ln.split(",")[1].strip() for ln in rows if ln and not ln.startswith("#")]


def _pix_fmt(png: Path) -> str:
    probe = shutil.which("ffprobe") or _ffmpeg().replace("ffmpeg", "ffprobe")
    out = subprocess.run([probe, "-v", "error", "-select_streams", "v:0", "-show_entries", "stream=pix_fmt",
                          "-of", "csv=p=0", str(png)], capture_output=True, text=True, check=True)
    return out.stdout.strip()


def _md5s(args: list[str]) -> list[str]:
    out = subprocess.run([_ffmpeg(), "-v", "error", *args, "-f", "framemd5", "-"], capture_output=True, text=True,
                         check=True)
    return [ln.rsplit(",", 1)[-1].strip() for ln in out.stdout.splitlines() if ln and not ln.startswith("#")]


def _concat_list(cam_dir: Path, names: list[str], tmp: Path) -> Path:
    lst = tmp / "frames.txt"
    lst.write_text("".join(f"file '{(cam_dir / 'data' / n).resolve().as_posix()}'\n" for n in names), encoding="utf-8")
    return lst


def pack_camera(cam_dir: Path, fps: float, delete_png=True) -> dict:
    cam_dir = Path(cam_dir)
    names = _frames(cam_dir)
    if not names:
        return {"frames": 0}
    fmt = _pix_fmt(cam_dir / "data" / names[0])
    x264 = ["-qp", "0", "-preset", "veryfast", "-g", "1", "-bf", "0"]
    if fmt in _GRAY8:
        video, codec = cam_dir / VIDEO, ["-c:v", "libx264", "-pix_fmt", "gray", *x264]
    elif fmt in _RGB8:
        video, codec = cam_dir / VIDEO, ["-c:v", "libx264rgb", *x264]
    else:  # 16-bit and anything else x264 can't hold losslessly
        video = cam_dir / VIDEO_FFV1
        codec = ["-c:v", "ffv1", "-level", "3", "-g", "1", "-slices", "4", "-slicecrc", "1"]
    for old in VIDEOS:
        (cam_dir / old).unlink(missing_ok=True)
    with tempfile.TemporaryDirectory() as td:
        lst = _concat_list(cam_dir, names, Path(td))
        src = ["-f", "concat", "-safe", "0", "-r", f"{fps:g}", "-i", str(lst)]
        subprocess.run([_ffmpeg(), "-v", "error", "-y", *src, *codec, str(video)], check=True)
        a = _md5s([*src, "-pix_fmt", fmt])
    b = _md5s(["-i", str(video), "-pix_fmt", fmt])
    if len(a) != len(names) or a != b:
        video.unlink(missing_ok=True)
        raise RuntimeError(f"{cam_dir}: lossless video does not match the PNG frames ({len(a)} vs {len(b)} frames)")
    png_bytes = sum((cam_dir / "data" / n).stat().st_size for n in names)
    if delete_png:
        shutil.rmtree(cam_dir / "data")
    return {"frames": len(names), "pix_fmt": fmt, "file": video.name, "png_bytes": png_bytes,
            "video_bytes": video.stat().st_size}


def pack(dataset: Path, fps: float, delete_png=True) -> dict:
    mav = Path(dataset) / "mav0"
    return {c.name: pack_camera(c, fps, delete_png) for c in sorted(mav.glob("cam*")) if (c / "data.csv").exists()}


def unpack(dataset: Path) -> int:
    """Restore mav0/camN/data/<t_ns>.png from the videos (leaves the videos)."""
    n = 0
    for cam in sorted((Path(dataset) / "mav0").glob("cam*")):
        video = video_path(cam)
        if video is None:
            continue
        names = _frames(cam)
        out = cam / "data"
        out.mkdir(exist_ok=True)
        # H.264 4:0:0 decodes as yuvj420p; write it back as 8-bit gray PNGs, as rendered
        fmt = ["-pix_fmt", "gray"] if video.suffix == ".mp4" and _pix_fmt(video) != "gbrp" else []
        with tempfile.TemporaryDirectory(dir=cam) as td:
            subprocess.run([_ffmpeg(), "-v", "error", "-i", str(video), *fmt, "-start_number", "0",
                            str(Path(td) / "%07d.png")], check=True)
            got = sorted(Path(td).glob("*.png"))
            if len(got) != len(names):
                raise RuntimeError(f"{video}: {len(got)} frames, data.csv lists {len(names)}")
            for p, name in zip(got, names):
                p.replace(out / name)
        n += len(names)
    return n


def frame_path(img_path) -> tuple[Path, str]:
    p = Path(img_path)
    return p.parent.parent, p.name


_READERS: dict = {}


class FrameReader:
    """Reads a camera's frames by file name from data/<name> or, when the PNGs were packed, from
    its packed video (intra-only, so seeking is exact)."""

    def __init__(self, cam_dir):
        import cv2

        self.cam_dir = Path(cam_dir)
        self.index = {n: i for i, n in enumerate(_frames(self.cam_dir))}
        self.video = video_path(self.cam_dir)
        self.cap = cv2.VideoCapture(str(self.video), cv2.CAP_FFMPEG) if self.video else None
        if self.cap is None or not self.cap.isOpened():
            raise RuntimeError(f"cannot open the packed video in {self.cam_dir}")
        self.next = 0
        self.gray = None

    def read(self, name, flags):
        import cv2

        k = self.index[name]
        if k != self.next:
            self.cap.set(cv2.CAP_PROP_POS_FRAMES, k)
        ok, img = self.cap.read()
        if not ok:
            raise RuntimeError(f"{self.video}: cannot decode frame {k} ({name})")
        self.next = k + 1
        if self.gray is None:
            self.gray = img.ndim == 2 or bool(np.array_equal(img[..., 0], img[..., 1])
                                                and np.array_equal(img[..., 1], img[..., 2]))
        if img.ndim == 3 and (flags == cv2.IMREAD_GRAYSCALE or (self.gray and flags == cv2.IMREAD_UNCHANGED)):
            img = img[..., 0].copy() if self.gray else cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        return img


def imread(img_path, flags=None):
    """cv2.imread for a dataset frame path mav0/camN/data/<name>, falling back to the packed video."""
    import cv2

    flags = cv2.IMREAD_UNCHANGED if flags is None else flags
    p = Path(img_path)
    if p.exists():
        return cv2.imread(str(p), flags)
    cam_dir, name = frame_path(p)
    if video_path(cam_dir) is None:
        return None
    key = str(cam_dir.resolve())
    if key not in _READERS:
        _READERS[key] = FrameReader(cam_dir)
    return _READERS[key].read(name, flags)

