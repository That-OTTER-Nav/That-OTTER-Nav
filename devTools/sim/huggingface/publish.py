"""Publish the pre-rendered library to the Hugging Face dataset repository.

    python publish.py prepare   # cleaned metadata + per-frame tables into STAGE (videos are not copied)
    python publish.py upload    # one commit per simulation; run again to resume
    python publish.py replace --only NAME...   # simulations that changed after they were uploaded (prepare them first)
    python publish.py imus      # every IMU's readings (`pvbench.simlib`'s, in IMUS) for the simulations uploaded so far
    python publish.py card      # README.md, index, reader and licenses for the simulations uploaded so far

Needs: pip install huggingface_hub pyarrow numpy pyyaml av, and `hf auth login`.

The robot logs and the traces cut from them are not published, only the simulations; the metadata names
the log a path came from. Paths of this computer are removed from the metadata.

A simulation that was rendered a second time with the cameras facing backwards (`python -m pvbench.twovio render`, in
REAR) is published as one simulation with four videos: the rear pair becomes cam2 and cam3.
"""

from __future__ import annotations

import argparse
import json
import re
import sys
import time
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
REPO = "jnemecek/FRC-VIO-sim"
LIBRARY = Path("D:/frc-sim-library/v3")
REAR = Path("D:/frc-sim-library/v3_rear")
TRACES = Path("D:/frc-sim-library/traces")
STAGE = Path("D:/frc-sim-library/hf_stage")
IMUS = Path("D:/vio-fix/simlib/imu")  # <scenario>/<variation>/<device>/{data.csv,heading.csv,sensor.yaml}
IMU_FILE = r"imus/\w[\w-]*/(data\.csv|heading\.csv|sensor\.yaml)"
CLEANED = ("sim/manifest.json", "sim/scenario.yaml", "sim/variation.json", "photonvision.json", "field.json")
# Of the rear render: its file -> where it goes in the simulation's folder
REAR_CLEANED = {"sim/manifest.json": "sim/rear/manifest.json", "sim/scenario.yaml": "sim/rear/scenario.yaml",
                "photonvision.json": "sim/rear/photonvision.json"}
REAR_FILES = {f"mav0/cam{i}/{f}": f"mav0/cam{i + 2}/{f}"
              for i in (0, 1) for f in ("data.csv", "data.mp4", "sensor.yaml")}
REAR_FILES["sim/camera_poses.csv"] = "sim/rear/camera_poses.csv"
# What both renders must have in common to be one simulation
SHARED = ("mav0/imu0/data.csv", "mav0/imu0/heading.csv", "mav0/odometry0/data.csv",
          "mav0/state_groundtruth_estimate0/data.csv", "field.json")
ROOTS = tuple(f"{p.as_posix()}/".lower() for p in (HERE.parents[2], LIBRARY.parent))
TAGS_MISSING = {f"{s}-{v}" for s in ("auto_2022_rapidreact_tank", "auto_trace_2024") for v in ("v00", "v01")}
TAGS_MISSING.add("teleop_trace_2024-v00")


def runs() -> list[Path]:
    return sorted(p for p in LIBRARY.glob("*/v[0-9][0-9]") if (p / "photonvision.json").exists())


def name(run: Path) -> str:
    return f"{run.parent.name}-{run.name}"


def rear_of(run: Path) -> Path | None:
    """The render of the same drive with the cameras facing backwards, if there is one."""
    rear = REAR / f"{run.parent.name}_rear" / run.name
    if not (rear / "photonvision.json").exists():
        return None
    for f in SHARED:
        a, b = run / f, rear / f
        if a.exists() != b.exists() or a.exists() and a.read_bytes() != b.read_bytes():
            raise ValueError(f"{rear}: {f} is not that of the front")
    return rear


def clean(text: str) -> str:
    """Absolute paths of this computer -> paths relative to the project or the library."""

    def fix(m):
        p = re.sub(r"[\\/]+", "/", m.group(0))
        for root in ROOTS:
            if p.lower().startswith(root):
                return p[len(root):]
        raise ValueError(f"unexpected absolute path: {p}")

    text = re.sub(r"\b[A-Za-z]:(?:\\|/(?!/))[^\"\n,]*", fix, text)
    if re.search(rf"{re.escape(Path.home().name)}|users[\\/]", text, re.I):
        raise ValueError("a personal path is left")
    return text


def csv(path: Path, cols: int) -> tuple[np.ndarray, np.ndarray]:
    """Timestamps stay exact: read as strings, not floats."""
    if not path.exists():
        return np.zeros(0, np.int64), np.zeros((0, cols))
    rows = [ln.split(",") for ln in path.read_text().splitlines() if ln and ln[0] != "#"]
    return (np.array([int(r[0]) for r in rows], np.int64),
            np.array([[float(x) for x in r[1:cols + 1]] for r in rows]).reshape(-1, cols))


def frame_index(cam: Path) -> dict[int, int]:
    """Timestamp -> index in the video."""
    return {int(ln.split(",")[0]): i for i, ln in enumerate(
        ln for ln in (cam / "data.csv").read_text().splitlines() if ln and ln[0] != "#")}


def frames_table(run: Path, rear: Path | None = None):
    import pyarrow as pa

    mav = run / "mav0"
    cams = [frame_index(mav / c) for c in ("cam0", "cam1")]
    t = np.array(sorted(set(cams[0]) | set(cams[1])), np.int64)
    gt_t, gt = csv(mav / "state_groundtruth_estimate0/data.csv", 10)
    if t[0] < gt_t[0] or t[-1] > gt_t[-1] + 5_000_000:
        raise ValueError(f"{run}: frames outside the ground truth")
    rel, grel = (t - gt_t[0]).astype(float), (gt_t - gt_t[0]).astype(float)
    q = gt[:, 3:7].copy()
    flips = np.cumprod(np.where(np.r_[1.0, np.sum(q[1:] * q[:-1], axis=1)] < 0, -1.0, 1.0))
    lerp = lambda a: np.stack([np.interp(rel, grel, a[:, i]) for i in range(a.shape[1])], 1)
    quat = lerp(q * flips[:, None])
    quat /= np.linalg.norm(quat, axis=1, keepdims=True)
    pose_t, poses = csv(run / "sim/camera_poses.csv", 14)
    if not np.array_equal(pose_t, t):
        raise ValueError(f"{run}: camera_poses.csv and the frames differ")

    f64, i64 = pa.float64(), pa.int64()
    vec = lambda a: pa.FixedSizeListArray.from_arrays(pa.array(np.ascontiguousarray(a).ravel(), f64), a.shape[1])
    cols = {"timestamp_ns": pa.array(t, i64)}
    for i, c in enumerate(cams):
        cols[f"cam{i}_frame"] = pa.array([c.get(int(x)) for x in t], pa.int32())
    cols |= {"gt_position": vec(lerp(gt[:, :3])), "gt_quaternion_wxyz": vec(quat), "gt_velocity": vec(lerp(gt[:, 7:10]))}
    for i in (0, 1):
        cols[f"cam{i}_position"] = vec(poses[:, 7 * i:7 * i + 3])
        cols[f"cam{i}_quaternion_wxyz"] = vec(poses[:, 7 * i + 3:7 * i + 7])

    if rear:
        # The rear pair takes every third moment of the front one: between those its rows are empty
        rear_t, rear_poses = csv(rear / "sim/camera_poses.csv", 14)
        at = np.searchsorted(t, rear_t)
        if at[-1] >= len(t) or not np.array_equal(t[at], rear_t):
            raise ValueError(f"{rear}: images at other times than the front's")
        there = np.zeros(len(t), bool)
        there[at] = True

        def sparse(a):
            full = np.zeros((len(t), a.shape[1]))
            full[at] = a
            return pa.FixedSizeListArray.from_arrays(pa.array(full.ravel(), f64), a.shape[1], mask=pa.array(~there))

        for i in (0, 1):
            c = frame_index(rear / f"mav0/cam{i}")
            if set(c) - set(rear_t.tolist()):
                raise ValueError(f"{rear}: camera_poses.csv and the frames differ")
            cols[f"cam{i + 2}_frame"] = pa.array([c.get(int(x)) for x in t], pa.int32())
        for i in (0, 1):
            cols[f"cam{i + 2}_position"] = sparse(rear_poses[:, 7 * i:7 * i + 3])
            cols[f"cam{i + 2}_quaternion_wxyz"] = sparse(rear_poses[:, 7 * i + 3:7 * i + 7])

    def since_last(path, width, names):
        """Samples in (previous frame, this frame], as one list per frame."""
        st, sv = csv(path, width)
        end = np.searchsorted(st, t, side="right")
        off = pa.array(np.r_[0, end], pa.int32())
        n = int(end[-1])
        yield pa.ListArray.from_arrays(off, pa.array(st[:n], i64))
        for a, b in names:
            v = sv[:n, a:b]
            yield pa.ListArray.from_arrays(off, vec(v) if b - a > 1 else pa.array(v[:, 0], f64))

    cols |= zip(("imu_t_ns", "imu_gyro", "imu_accel"), since_last(mav / "imu0/data.csv", 6, [(0, 3), (3, 6)]))
    cols |= zip(("heading_t_ns", "heading_yaw", "heading_yaw_rate"),
                since_last(mav / "imu0/heading.csv", 2, [(0, 1), (1, 2)]))
    cols |= zip(("odom_t_ns", "odom_pose_xyyaw", "odom_velocity"),
                since_last(mav / "odometry0/data.csv", 6, [(0, 3), (3, 6)]))
    return pa.table(cols), gt


def camera(meta: dict, sensor: dict, preset) -> dict:
    return {"resolution": "x".join(map(str, sensor["resolution"])), "color": meta["color"],
            "sensor": meta.get("sensor") or preset or "generic", "hfov_deg": round(float(np.degrees(
                2 * np.arctan(sensor["resolution"][0] / 2 / sensor["intrinsics"][0]))), 1)}


def prepare_one(run: Path) -> dict:
    import pyarrow.parquet as pq

    out = STAGE / "sims" / run.parent.name / run.name
    (out / "sim").mkdir(parents=True, exist_ok=True)
    for f in CLEANED:
        if (run / f).exists():
            (out / f).write_text(clean((run / f).read_text(encoding="utf-8")), encoding="utf-8", newline="\n")
    rear = rear_of(run)
    if rear:
        (out / "sim/rear").mkdir(exist_ok=True)
        for f, to in REAR_CLEANED.items():
            (out / to).write_text(clean((rear / f).read_text(encoding="utf-8")), encoding="utf-8", newline="\n")
    table, gt = frames_table(run, rear)
    pq.write_table(table, out / "frames.parquet", compression="zstd")

    meta = json.loads((out / "photonvision.json").read_text(encoding="utf-8"))
    sc = yaml.safe_load((out / "sim/scenario.yaml").read_text(encoding="utf-8"))
    sensors = [yaml.safe_load((run / f"mav0/cam{i}/sensor.yaml").read_text()) for i in (0, 1)]
    cam0 = meta["cameras"]
    t = table["timestamp_ns"].to_numpy()
    count = [table.num_rows - table[f"cam{i}_frame"].null_count for i in (0, 1)]
    paired = sum(a is not None and b is not None for a, b in
                 zip(table["cam0_frame"].to_pylist(), table["cam1_frame"].to_pylist()))
    size = sum(p.stat().st_size for p in run.rglob("*") if p.is_file())
    rear_paired = None
    if rear:
        size += sum((rear / f).stat().st_size for f in (*REAR_FILES, *REAR_CLEANED))
        rear_paired = sum(a is not None and b is not None for a, b in
                          zip(table["cam2_frame"].to_pylist(), table["cam3_frame"].to_pylist()))
    row = {"sim": name(run), "scenario": run.parent.name, "variation": run.name,
           "path": f"sims/{run.parent.name}/{run.name}", "field_year": sc["field"]["year"],
           "field_variant": sc["field"]["variant"], "apriltags": bool(sc["field"]["year"] and sc["field"]["tags"]),
           "tag_family": meta.get("tag_family"), "tag_size_m": meta.get("tag_size_m"),
           "hard_match": bool(sc.get("hard_match")), "motion": sc["robot"]["motion"]["type"],
           "drivetrain": sc["robot"]["drivetrain"], "imu": sc["robot"]["imu"]["preset"],
           "has_raw_imu": (run / "mav0/imu0/data.csv").exists(),
           "duration_s": round(float(t[-1] - t[0]) / 1e9, 2),
           "distance_m": round(float(np.linalg.norm(np.diff(gt[:, :2], axis=0), axis=1).sum()), 2),
           "max_speed_mps": round(float(np.linalg.norm(gt[:, 7:9], axis=1).max()), 2),
           "fps": float(sensors[0]["rate_hz"]), "baseline_m": meta["stereo"]["baseline_m"],
           "matched_cameras": meta["stereo"].get("matched", True), "shutter": sc["robot"]["cameras"]["shutter"]["type"],
           "cam0_frames": count[0], "cam1_frames": count[1], "paired_frames": paired,
           "videos": 4 if rear else 2, "rear_paired_frames": rear_paired,
           "rear_fps": float(yaml.safe_load((rear / "mav0/cam0/sensor.yaml").read_text())["rate_hz"]) if rear else None}
    for i, m in enumerate((cam0, cam0.get("cam1") or cam0)):
        row |= {f"cam{i}_{k}": v for k, v in camera(m, sensors[i], None).items()}
    row |= {"lighting": sc["conditions"]["lighting"], "venue": sc["conditions"].get("venue"),
            "renderer": meta["source"], "size_mb": round(size / 1e6, 1),
            "known_issue": "some AprilTags behind clear panels are missing from the images"
            if name(run) in TAGS_MISSING else None, "description": meta["notes"]}
    (out / "row.json").write_text(json.dumps(row))
    return row


def prepare(only=None, workers=4):
    todo = [r for r in runs() if not only or name(r) in only]
    with ProcessPoolExecutor(workers) as ex:
        rows = list(ex.map(prepare_one, todo))
    print(f"prepared {len(rows)} simulations, {sum(r['size_mb'] for r in rows) / 1e3:.1f} GB with videos")


def staged() -> dict[str, dict]:
    rows = [json.loads(p.read_text()) for p in STAGE.glob("sims/*/*/row.json")]
    for r in rows:  # prepared before there were rear cameras
        for k, v in (("videos", 2), ("rear_paired_frames", None), ("rear_fps", None)):
            r.setdefault(k, v)
    return {r["sim"]: r for r in sorted(rows, key=lambda r: r["sim"])}


def files(row: dict) -> dict[str, Path]:
    """Path in the simulation's folder -> local file: the cleaned copy where there is one."""
    run, out = LIBRARY / row["scenario"] / row["variation"], STAGE / row["path"]
    found = {p.relative_to(run).as_posix(): p for p in run.rglob("*") if p.is_file()}
    unknown = [f for f in found if not re.fullmatch(
        r"mav0/\w+/(data\.csv|heading\.csv|sensor\.yaml|data\.mp4)|sim/camera_poses\.csv|sim/validation\.json"
        r"|sim/textures/[\w.]+\.png", f) and f not in CLEANED]
    if unknown:
        raise ValueError(f"{row['sim']}: files not known to be publishable: {unknown}")
    if "sim/validation.json" in found:
        clean(found["sim/validation.json"].read_text(encoding="utf-8"))  # raises on a personal path
    found |= {f: out / f for f in CLEANED if f in found}
    if row["videos"] == 4:
        rear = rear_of(run)
        found |= {to: rear / f for f, to in REAR_FILES.items()} | {to: out / to for to in REAR_CLEANED.values()}
    return found | {"frames.parquet": out / "frames.parquet"}


def uploaded(api) -> set[str]:
    """Simulations complete on the Hub: each is one commit, so its table is there only with the rest."""
    found = re.findall(r"^sims/([^/]+)/([^/]+)/frames\.parquet$",
                       "\n".join(api.list_repo_files(REPO, repo_type="dataset")), re.M)
    return {f"{s}-{v}" for s, v in found}


def upload(only=None, replace=False, message=None):
    """New simulations or, with replace, the named ones again: one commit each, and the Hub leaves out
    files that didn't change."""
    from huggingface_hub import CommitOperationAdd, HfApi

    api = HfApi()
    done = uploaded(api)
    if replace and set(only or ()) - done:
        raise ValueError(f"not on the Hub yet: {sorted(set(only) - done)}")
    todo = [r for n, r in staged().items() if (n in done) == replace and (n in only if only else not replace)]
    todo.sort(key=lambda r: (r["variation"], r["scenario"]))  # every scenario early on
    print(f"{len(done)} on the Hub, {len(todo)} to {'replace' if replace else 'upload'}", flush=True)
    for i, r in enumerate(todo, 1):
        ops = [CommitOperationAdd(f"{r['path']}/{k}", str(p)) for k, p in files(r).items()]
        t0 = time.time()
        for attempt in range(6):
            try:
                api.create_commit(REPO, ops, repo_type="dataset", commit_message=f"{'Replace' if replace else 'Add'} {r['sim']}{': ' + message if message else ''}")
                break
            except Exception as e:  # network trouble: a retry sends only the missing chunks
                print(f"  {r['sim']}: {type(e).__name__}: {str(e)[:300]}", flush=True)
                if attempt == 5 or getattr(getattr(e, "response", None), "status_code", 0) in (401, 402, 403):
                    raise
                time.sleep(30 * 2**attempt)
                ops = [CommitOperationAdd(f"{r['path']}/{k}", str(p)) for k, p in files(r).items()]
        dt = time.time() - t0
        print(f"{i}/{len(todo)} {r['sim']} {r['size_mb']:.0f} MB in {dt:.0f} s ({r['size_mb'] / dt:.1f} MB/s)", flush=True)
    card(api)


def imus_on_hub(api) -> dict[str, int]:
    """Simulation -> how many devices' readings it has on the Hub."""
    found = re.findall(r"^sims/([^/]+)/([^/]+)/imus/[^/]+/sensor\.yaml$",
                       "\n".join(api.list_repo_files(REPO, repo_type="dataset")), re.M)
    return Counter(f"{s}-{v}" for s, v in found)


def imus(only=None, message=None, per_commit=13):
    """Add imus/<device>/ to the simulations. Nothing else in them changes."""
    from huggingface_hub import CommitOperationAdd, HfApi

    api = HfApi()
    done, have = uploaded(api), imus_on_hub(api)
    todo = []
    for n, r in staged().items():
        src = IMUS / r["scenario"] / r["variation"]
        if n not in done or n in have or not src.exists() or only and n not in only:
            continue
        found = {f"imus/{p.relative_to(src).as_posix()}": p for p in sorted(src.rglob("*")) if p.is_file()}
        bad = [f for f in found if not re.fullmatch(IMU_FILE, f)]
        if bad:
            raise ValueError(f"{n}: files not known to be publishable: {bad}")
        for p in found.values():
            if p.suffix == ".yaml":
                clean(p.read_text(encoding="utf-8"))  # raises on a personal path
        todo.append([CommitOperationAdd(f"{r['path']}/{f}", str(p)) for f, p in found.items()])
    print(f"{len(have)} on the Hub, {len(todo)} to add", flush=True)
    for i in range(0, len(todo), per_commit):
        part = todo[i:i + per_commit]
        api.create_commit(REPO, sum(part, []), repo_type="dataset",
                          commit_message=f"Add IMU readings to {len(part)} simulations{': ' + message if message else ''}")
        print(f"{i + len(part)}/{len(todo)}", flush=True)
    card(api)


def card(api=None):
    import pyarrow as pa
    import pyarrow.parquet as pq
    from huggingface_hub import CommitOperationAdd, HfApi

    api = api or HfApi()
    done = uploaded(api)
    rows = [r for n, r in staged().items() if n in done]
    if not rows:
        sys.exit("nothing uploaded yet")
    devices = imus_on_hub(api)
    for r in rows:
        r["imus"] = devices.get(r["sim"], 0)
    keys = list(rows[0])
    pq.write_table(pa.table({k: [r[k] for r in rows] for k in keys}), STAGE / "sims.parquet")
    configs = [{"config_name": "index", "default": True, "data_files": "sims.parquet"}] + [
        {"config_name": r["sim"], "data_files": f"{r['path']}/frames.parquet"} for r in rows]
    front = {"license": "gpl-3.0", "pretty_name": "FRC VIO sim", "language": ["en"],
             "task_categories": ["robotics"],
             "tags": ["visual-inertial-odometry", "slam", "stereo", "imu", "apriltag", "frc", "first-robotics",
                      "synthetic", "simulation", "euroc", "isaac-sim"],
             "size_categories": ["100K<n<1M" if sum(r["cam0_frames"] for r in rows) >= 1e5 else "10K<n<100K"],
             "configs": configs}
    by = {}
    for r in rows:
        by.setdefault(r["scenario"], []).append(r)
    span = lambda v, f="{:.0f}": f.format(min(v)) if f.format(min(v)) == f.format(max(v)) else \
        f"{f.format(min(v))}–{f.format(max(v))}"
    lines = ["| Scenario | Sims | With four videos | Field | Drivetrain | Length (s) | Size each (GB) | What it is |",
             "|---|---|---|---|---|---|---|---|"]
    for s, rs in by.items():
        lines.append(f"| `{s}` | {len(rs)} | {', '.join(r['variation'] for r in rs if r['videos'] == 4)} | "
                     f"{rs[0]['field_year'] or 'none'} | {rs[0]['drivetrain']} | "
                     f"{span([r['duration_s'] for r in rs])} | {span([r['size_mb'] / 1e3 for r in rs], '{:.1f}')} | "
                     f"{rs[0]['description']} |")
    text = (HERE / "CARD.md").read_text(encoding="utf-8")
    four = [r for r in rows if r["videos"] == 4]
    values = {"SIMS": len(rows), "FRAMES": f"{sum(r['paired_frames'] for r in rows):,}",
              "IMU_SIMS": sum(r["imus"] > 0 for r in rows), "FOUR": len(four), "REAR_FRAMES": f"{sum(r['rear_paired_frames'] for r in four):,}",
              "FOUR_LIST": ", ".join(f"`{r['sim']}`" for r in four),
              "GB": f"{sum(r['size_mb'] for r in rows) / 1e3:.0f}", "SCENARIOS": len(by),
              "MINUTES": f"{sum(r['duration_s'] for r in rows) / 60:.0f}", "TABLE": "\n".join(lines),
              "ISSUES": ", ".join(f"`{r['sim']}`" for r in rows if r["known_issue"]) or "none"}
    for k, v in values.items():
        text = text.replace("{{" + k + "}}", str(v))
    if "{{" in text:
        raise ValueError("a placeholder is left in the card")
    (STAGE / "README.md").write_text("---\n" + yaml.safe_dump(front, sort_keys=False, width=1000) + "---\n\n" + text,
                                     encoding="utf-8", newline="\n")
    ops = [CommitOperationAdd("README.md", str(STAGE / "README.md")),
           CommitOperationAdd("sims.parquet", str(STAGE / "sims.parquet")),
           CommitOperationAdd("frc_vio_sim.py", str(HERE / "frc_vio_sim.py"))]
    ops += [CommitOperationAdd(f"licenses/{p.name}", str(p)) for p in sorted((TRACES / "licenses").glob("*.LICENSE"))]
    api.create_commit(REPO, ops, repo_type="dataset", commit_message=f"Dataset card and index: {len(rows)} simulations")
    print(f"card and index: {len(rows)} simulations")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", choices=("prepare", "upload", "replace", "imus", "card"))
    ap.add_argument("--only", nargs="*", help="simulation names, e.g. spike_2024-v00")
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--message", help="replace, imus: what changed, for the commit")
    a = ap.parse_args()
    if a.cmd == "prepare":
        prepare(a.only, a.workers)
    elif a.cmd == "upload":
        upload(a.only)
    elif a.cmd == "replace":
        if not a.only:
            ap.error("replace needs --only")
        upload(a.only, replace=True, message=a.message)
    elif a.cmd == "imus":
        imus(a.only, a.message)
    else:
        card()


if __name__ == "__main__":
    main()
