"""Use the FRC-VIO-sim dataset one simulation at a time, without keeping it on disk.

    pip install huggingface_hub av numpy pyarrow

    import frc_vio_sim as fvs
    for s in fvs.list_sims(field_year=2025): print(s["sim"], s["duration_s"], s["size_mb"])
    for f in fvs.stream("spike_2024-v00", stop=100):
        f["cam0"], f["cam1"], f["gt_position"], f["imu_gyro"]   # images are numpy arrays

Simulations with a second stereo pair that faces backwards (list_sims(videos=4)) also have "cam2" and "cam3".

`stream` decodes the videos over HTTP range requests: nothing is written to disk. `download` fetches
one simulation's folder, and `unpack` turns its videos into the PNG files EuRoC tools expect.
Command line: python frc_vio_sim.py {list,download,unpack} ...
"""

from __future__ import annotations

import argparse
import shutil
from fractions import Fraction
from pathlib import Path

REPO = "jnemecek/FRC-VIO-sim"
_BLOCK = 8 * 2**20  # bytes fetched per HTTP request while streaming a video


def _open(path, root=None):
    """A file of the dataset: from a local copy at `root`, or from the Hub."""
    if root is not None:
        return open(Path(root) / path, "rb")
    from huggingface_hub import HfFileSystem

    return HfFileSystem().open(f"datasets/{REPO}/{path}", "rb", block_size=_BLOCK)


def _table(path, root=None):
    import pyarrow.parquet as pq

    with _open(path, root) as f:
        return pq.read_table(f)


def folder(sim: str) -> str:
    """'spike_2024-v00' -> 'sims/spike_2024/v00'"""
    scenario, _, variation = sim.rpartition("-")
    return f"sims/{scenario}/{variation}"


def list_sims(root=None, **equals) -> list[dict]:
    """The index, one dict per simulation, keeping those whose columns equal the given values."""
    return [r for r in _table("sims.parquet", root).to_pylist() if all(r[k] == v for k, v in equals.items())]


class Video:
    """Frames of a camera's lossless video by index. Every frame is a keyframe, so seeking is exact."""

    def __init__(self, file):
        import av

        self.file = file
        self.container = av.open(file)
        self.stream = self.container.streams.video[0]
        self.stream.thread_type = "AUTO"
        self.ticks = 1 / (self.stream.average_rate * self.stream.time_base)  # per frame
        self.first = self.stream.start_time or 0
        self.frames = None
        self.next = 0

    def read(self, k: int):
        """Frame k: uint8, HxW for a mono camera, HxWx3 RGB for a color one."""
        if self.frames is None or not self.next <= k <= self.next + 8:
            self.container.seek(int(self.first + round(k * self.ticks)), stream=self.stream)
            self.frames = self.container.decode(self.stream)
        for frame in self.frames:
            i = round((frame.pts - self.first) / self.ticks)
            if i >= k:
                break
        else:
            raise IndexError(f"frame {k} is past the end of the video")
        if i != k:
            raise RuntimeError(f"asked for frame {k}, got {i}")
        self.next = k + 1
        return _image(frame)

    def close(self):
        self.container.close()
        self.file.close()


def _image(frame):
    import numpy as np

    if frame.format.name.startswith(("yuv", "gray")):  # mono: the pixels are the luma plane, as stored
        p = frame.planes[0]
        return np.frombuffer(p, np.uint8).reshape(p.height, p.line_size)[:, : p.width].copy()
    return frame.to_ndarray(format="rgb24")


def stream(sim: str, start=0, stop=None, step=1, images=True, root=None, cameras=None):
    """Yield one dict per camera timestamp: the columns of frames.parquet plus "cam0" and "cam1"
    (numpy images, None where that camera has no frame), and "cam2" and "cam3" where there is a rear pair.

    The rear pair is slower than the front one, so it is None at most timestamps. cameras=("cam0", "cam1")
    fetches only those videos.

    With step > 1, only the yielded rows' IMU, heading and odometry samples are included: use
    step=1 for inertial work."""
    d = folder(sim)
    rows = _table(f"{d}/frames.parquet", root)
    videos = {}
    try:
        if images:
            for cam in cameras or [f"cam{i}" for i in range(4) if f"cam{i}_frame" in rows.column_names]:
                videos[cam] = Video(_open(f"{d}/mav0/{cam}/data.mp4", root))
        for i in range(*slice(start, stop, step).indices(rows.num_rows)):
            row = rows.slice(i, 1).to_pylist()[0]
            for cam, video in videos.items():
                k = row[f"{cam}_frame"]
                row[cam] = None if k is None else video.read(k)
            yield row
    finally:
        for video in videos.values():
            video.close()


def download(sim: str, to="FRC-VIO-sim") -> Path:
    """Fetch one simulation's folder (EuRoC layout) and return its path."""
    from huggingface_hub import snapshot_download

    snapshot_download(REPO, repo_type="dataset", local_dir=to, allow_patterns=f"{folder(sim)}/*")
    return Path(to) / folder(sim)


def unpack(sim_dir, delete_videos=False) -> int:
    """Write mav0/camN/data/<timestamp>.png from the videos of a downloaded simulation."""
    import av

    n = 0
    for cam in sorted((Path(sim_dir) / "mav0").glob("cam*")):
        names = [ln.split(",")[1].strip() for ln in (cam / "data.csv").read_text().splitlines() if ln[:1] != "#" and ln]
        tmp = cam / "data.partial"
        shutil.rmtree(tmp, ignore_errors=True)
        tmp.mkdir()
        count = 0
        with av.open(str(cam / "data.mp4")) as c:
            for frame in c.decode(video=0):
                img = _image(frame)
                fmt = "gray" if img.ndim == 2 else "rgb24"
                png = av.CodecContext.create("png", "w")
                png.width, png.height, png.pix_fmt = img.shape[1], img.shape[0], fmt
                png.time_base = Fraction(1, 60)
                data = b"".join(bytes(p) for p in png.encode(av.VideoFrame.from_ndarray(img, format=fmt)))
                (tmp / names[count]).write_bytes(data)
                count += 1
        if count != len(names):
            raise RuntimeError(f"{cam}: {count} frames, data.csv lists {len(names)}")
        tmp.replace(cam / "data")
        if delete_videos:
            (cam / "data.mp4").unlink()
        n += count
    return n


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("list", help="print the simulations")
    p = sub.add_parser("download", help="fetch one simulation")
    p.add_argument("sim")
    p.add_argument("--to", default="FRC-VIO-sim")
    p.add_argument("--unpack", action="store_true", help="also write the PNG frames")
    p = sub.add_parser("unpack", help="write the PNG frames of a downloaded simulation")
    p.add_argument("dir")
    a = ap.parse_args()
    if a.cmd == "list":
        for s in list_sims():
            print(f"{s['sim']:<42}{s['field_year'] or '-':>5} {s['drivetrain']:<7}{s['imu']:<14}"
                  f"{s['duration_s']:6.1f} s {s['size_mb']:7.0f} MB  {s['videos']} videos")
    elif a.cmd == "download":
        d = download(a.sim, a.to)
        if a.unpack:
            unpack(d)
        print(d)
    else:
        print(unpack(a.dir), "frames")


if __name__ == "__main__":
    main()
