"""Download benchmark datasets into a data folder (development only).

    python devTools/datasets/fetch_datasets.py --root F:/vio-data euroc kitti
    python devTools/datasets/fetch_datasets.py --root F:/vio-data tumvi penncosyvio
    python devTools/datasets/fetch_datasets.py --list

EuRoC MAV comes from the ETH Research Collection, which now serves each
environment as one large zip (ROS bags and ASL zips of every sequence). Only
the ASL zip of each sequence is fetched, with HTTP range requests, and checked
against the archive's CRC-32. KITTI odometry comes from the KITTI S3 bucket;
its data is CC BY-NC-SA 3.0 (non-commercial), so use it for benchmarks only
and never ship it.

TUM-VI (CC BY 4.0) comes from TUM's CDN: the 512x512 EuRoC export of the six
room sequences (the only ones with motion capture over the whole run), each
checked against TUM's .md5. PennCOSYVIO comes from Penn's server (VI-sensor
tar, 10.5 GB), the project site (Kalibr stereo calibration) and its GitHub repo
(ground truth); Penn lists no checksums, so these are checked against SHA-256
values of the copies first downloaded. Both are converted into the EuRoC
layout with devTools/datasets/vioconv (needs numpy and pyyaml).

Layout written under --root (default: $VIO_DATA):
    euroc/download/<seq>.zip   euroc/<seq>/mav0/...   (devTools/datasets/FORMAT.md)
    kitti/download/*.zip       kitti/dataset/{sequences,poses}/...
    tumvi/download/*.tar       tumvi/raw/...           tumvi/<room>/mav0/...
    penncosyvio/download/...   penncosyvio/raw/...     penncosyvio/<seq>/mav0/...
(the converted folders hard-link the raw images, so keep raw/)
Existing complete files are skipped, so the script can be rerun after an
interruption.
"""

from __future__ import annotations

import argparse
import hashlib
import os
import struct
import sys
import urllib.request
import zipfile
import zlib
from pathlib import Path

ETH = "https://www.research-collection.ethz.ch/server/api/core/bitstreams/{}/content"
ARCHIVES = {
    "machine_hall": "7b2419c1-62b5-4714-b7f8-485e5fe3e5fe",
    "vicon_room1": "02ecda9a-298f-498b-970c-b7c44334d880",
    "vicon_room2": "ea12bc01-3677-4b4c-853d-87c7870b8c44",
}
EUROC = {
    "MH_01_easy": "machine_hall",
    "MH_02_easy": "machine_hall",
    "MH_03_medium": "machine_hall",
    "MH_04_difficult": "machine_hall",
    "MH_05_difficult": "machine_hall",
    "V1_01_easy": "vicon_room1",
    "V1_02_medium": "vicon_room1",
    "V1_03_difficult": "vicon_room1",
    "V2_01_easy": "vicon_room2",
    "V2_02_medium": "vicon_room2",
    "V2_03_difficult": "vicon_room2",
}
KITTI_S3 = "https://s3.eu-central-1.amazonaws.com/avg-kitti/"
KITTI = {  # file: size in bytes
    "data_odometry_calib.zip": 600238,
    "data_odometry_poses.zip": 1309620,
    "data_odometry_gray.zip": 23166524501,
}
TUMVI_ROOMS = tuple(f"room{i}" for i in range(1, 7))
# Penn lists no checksums: SHA-256 of the copies downloaded 2026-12-23
PENN_SHA256 = {
    "visensor.tar": "255bd07baee0e0d6c667f6a34d20d76d65a63be5e896087e62ebe02d41d10081",
    "visensor_calib.zip": "4d8faa51d608c72a6130efaf0693ee3c64af0d1a0d5b45942e86eaa40259d602",
    "gt/af/pose.txt": "ffff4edec2d21ec3a74355d1df4216c0e1bae0197a20c7fee1a02d6eac1dfc2f",
    "gt/as/pose.txt": "bf1535a6376da72f7f5577c97065598bd548c44a60966599ef0bc5544209bb95",
    "gt/bf/pose.txt": "b2f39e8d99b8b70a1c8ab5bedc1486abd86fd2afdadf4e9256a59048efb0df21",
    "gt/bs/pose.txt": "d243f95b22dffbb1891b2152a477dd60175ea15b43d7c33d41dca3fadcb75f73",
    "tags.txt": "655fd09462b687f29774786b4ee10dd677600b4355ff1665ee7adf5a265c03da",
}

CHUNK = 64 << 20


def _get(url: str, start: int | None = None, end: int | None = None):
    headers = {"User-Agent": "photonvision-vio-dataset-fetch"}
    if start is not None:
        headers["Range"] = f"bytes={start}-{'' if end is None else end}"
    return urllib.request.urlopen(
        urllib.request.Request(url, headers=headers), timeout=120
    )


def _range(url: str, start: int, end: int) -> bytes:
    with _get(url, start, end) as r:
        return r.read()


def _remote_size(url: str) -> int:
    with _get(url, 0, 0) as r:
        return int(r.headers["Content-Range"].split("/")[1])


def central_directory(url: str) -> dict[str, tuple[int, int, int, int, int]]:
    """name -> (method, compressed size, size, local header offset, crc32)"""
    total = _remote_size(url)
    tail = _range(url, max(0, total - 65558), total - 1)
    i = tail.rfind(b"PK\x05\x06")
    if i < 0:
        raise RuntimeError(f"{url}: no zip end of central directory")
    entries = struct.unpack("<H", tail[i + 10 : i + 12])[0]
    cd_size, cd_off = struct.unpack("<II", tail[i + 12 : i + 20])
    j = tail.rfind(b"PK\x06\x07")
    if j >= 0:
        (z64,) = struct.unpack("<Q", tail[j + 8 : j + 16])
        entries, cd_size, cd_off = struct.unpack(
            "<QQQ", _range(url, z64, z64 + 55)[32:56]
        )
    cd = _range(url, cd_off, cd_off + cd_size - 1)
    out, p = {}, 0
    for _ in range(entries):
        sig, method, crc, csize, usize, nlen, xlen, clen, lho = struct.unpack(
            "<I6xH4xIIIHHH8xI", cd[p : p + 46]
        )
        if sig != 0x02014B50:
            raise RuntimeError("bad central directory")
        name = cd[p + 46 : p + 46 + nlen].decode("utf-8", "replace")
        extra, q = cd[p + 46 + nlen : p + 46 + nlen + xlen], 0
        while q + 4 <= len(extra):
            hid, hlen = struct.unpack("<HH", extra[q : q + 4])
            if hid == 1:
                vals = list(
                    struct.unpack(
                        f"<{hlen // 8}Q", extra[q + 4 : q + 4 + hlen // 8 * 8]
                    )
                )
                if usize == 0xFFFFFFFF:
                    usize = vals.pop(0)
                if csize == 0xFFFFFFFF:
                    csize = vals.pop(0)
                if lho == 0xFFFFFFFF:
                    lho = vals.pop(0)
            q += 4 + hlen
        out[name] = (method, csize, usize, lho, crc)
        p += 46 + nlen + xlen + clen
    return out


def fetch_member(url: str, member: tuple[int, int, int, int, int], dest: Path) -> None:
    method, csize, usize, lho, want_crc = member
    if dest.exists() and dest.stat().st_size == usize:
        print(f"  {dest.name}: already here")
        return
    if method not in (0, 8):
        raise RuntimeError(f"unsupported zip method {method}")
    nlen, xlen = struct.unpack("<HH", _range(url, lho, lho + 29)[26:30])
    start = lho + 30 + nlen + xlen
    decomp = zlib.decompressobj(-15) if method == 8 else None
    part = dest.with_suffix(dest.suffix + ".part")
    crc = done = 0
    with open(part, "wb") as f:
        pos = start
        while pos < start + csize:
            end = min(pos + CHUNK, start + csize) - 1
            data = _range(url, pos, end)
            pos = end + 1
            if decomp:
                data = decomp.decompress(data)
            f.write(data)
            crc, done = zlib.crc32(data, crc), done + len(data)
            print(
                f"\r  {dest.name}: {done / 1e6:.0f} / {usize / 1e6:.0f} MB",
                end="",
                flush=True,
            )
        if decomp:
            data = decomp.flush()
            f.write(data)
            crc, done = zlib.crc32(data, crc), done + len(data)
    print()
    if done != usize or crc != want_crc:
        raise RuntimeError(
            f"{dest.name}: size {done}/{usize}, crc {crc:08x}/{want_crc:08x}"
        )
    part.replace(dest)


def fetch_file(url: str, size: int, dest: Path) -> None:
    """Plain download, resumed from a .part file."""
    if dest.exists() and dest.stat().st_size == size:
        print(f"  {dest.name}: already here")
        return
    part = dest.with_suffix(dest.suffix + ".part")
    have = part.stat().st_size if part.exists() else 0
    with open(part, "ab") as f:
        while have < size:
            end = min(have + CHUNK, size) - 1
            f.write(_range(url, have, end))
            have = end + 1
            print(
                f"\r  {dest.name}: {have / 1e9:.2f} / {size / 1e9:.2f} GB",
                end="",
                flush=True,
            )
    print()
    if part.stat().st_size != size:
        raise RuntimeError(f"{dest.name}: size {part.stat().st_size} != {size}")
    part.replace(dest)


def safe_extract(zip_path: Path, into: Path) -> None:
    with zipfile.ZipFile(zip_path) as z:
        root = into.resolve()
        for name in z.namelist():
            target = (into / name).resolve()
            if root != target and root not in target.parents:
                raise RuntimeError(f"{zip_path.name}: unsafe path {name}")
        z.extractall(into)  # checks every member's CRC-32 while reading


def euroc(root: Path, sequences: list[str]) -> None:
    dl = root / "euroc" / "download"
    dl.mkdir(parents=True, exist_ok=True)
    directories: dict[str, dict] = {}
    for seq in sequences:
        archive = EUROC[seq]
        url = ETH.format(ARCHIVES[archive])
        if archive not in directories:
            directories[archive] = central_directory(url)
        zip_path = dl / f"{seq}.zip"
        fetch_member(url, directories[archive][f"{archive}/{seq}/{seq}.zip"], zip_path)
        out = root / "euroc" / seq
        if not (out / "mav0" / "state_groundtruth_estimate0" / "data.csv").exists():
            print(f"  {seq}: unpacking")
            out.mkdir(parents=True, exist_ok=True)
            safe_extract(zip_path, out)


def kitti(root: Path) -> None:
    dl = root / "kitti" / "download"
    dl.mkdir(parents=True, exist_ok=True)
    for name, size in KITTI.items():
        fetch_file(KITTI_S3 + name, size, dl / name)
    marker = root / "kitti" / ".unpacked"
    if not marker.exists():
        for name in KITTI:
            print(f"  {name}: unpacking")
            safe_extract(dl / name, root / "kitti")
        marker.write_text("ok\n")


def _digest(path: Path, algo: str) -> str:
    h = hashlib.new(algo)
    with open(path, "rb") as f:
        for block in iter(lambda: f.read(CHUNK), b""):
            h.update(block)
    return h.hexdigest()


def _small(url: str, dest: Path) -> None:
    if not dest.exists():
        dest.parent.mkdir(parents=True, exist_ok=True)
        with _get(url) as r:
            dest.write_bytes(r.read())


def tumvi(root: Path, rooms: list[str]) -> None:
    from vioconv import tumvi as conv

    dl = root / "tumvi" / "download"
    dl.mkdir(parents=True, exist_ok=True)
    for room in rooms:
        url = conv.URL.format(room)
        tar = dl / f"dataset-{room}_512_16.tar"
        fetch_file(url, _remote_size(url), tar)
        _small(url + ".md5", tar.with_suffix(".tar.md5"))
        want = tar.with_suffix(".tar.md5").read_text().split()[0]
        if _digest(tar, "md5") != want:
            raise RuntimeError(f"{tar.name}: md5 does not match TUM's")
        if not (root / "tumvi" / room / "photonvision.json").exists():
            print(f"  {room}: unpacking and converting")
            conv.convert(
                conv.unpack(tar, root / "tumvi" / "raw"), root / "tumvi" / room
            )


def penncosyvio(root: Path) -> None:
    import zipfile as _zip

    from vioconv import penncosyvio as conv

    d = root / "penncosyvio"
    dl = d / "download"
    dl.mkdir(parents=True, exist_ok=True)
    fetch_file(conv.URL, _remote_size(conv.URL), dl / "visensor.tar")
    _small(conv.CALIB_URL, dl / "visensor_calib.zip")
    for s in conv.SEQUENCES:
        _small(conv.GT_URL.format(s), dl / "gt" / s / "pose.txt")
    _small(conv.TAGS_URL, dl / "tags.txt")
    for name, want in PENN_SHA256.items():
        if _digest(dl / name, "sha256") != want:
            raise RuntimeError(
                f"penncosyvio {name}: SHA-256 differs from the recorded copy"
            )
    raw = d / "raw"
    if not (raw / "visensor").exists():
        print("  penncosyvio: unpacking")
        conv.unpack(dl / "visensor.tar", raw)
    with _zip.ZipFile(dl / "visensor_calib.zip") as z:
        z.extract("visensor_calib.yaml", raw / "calib")
    for s in conv.SEQUENCES:
        if not (d / s / "field.json").exists():
            conv.convert(
                raw / "visensor" / s,
                dl / "gt" / s / "pose.txt",
                raw / "calib" / "visensor_calib.yaml",
                d / s,
                tags_txt=dl / "tags.txt",
            )


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument(
        "datasets",
        nargs="*",
        help="euroc, kitti, tumvi, penncosyvio, or EuRoC sequence names or TUM-VI rooms",
    )
    ap.add_argument(
        "--root",
        default=os.environ.get("VIO_DATA"),
        help="data folder (default: $VIO_DATA)",
    )
    ap.add_argument("--list", action="store_true", help="list what can be fetched")
    args = ap.parse_args(argv)
    if args.list:
        print("euroc:", " ".join(EUROC))
        print("kitti:", " ".join(f"{k} ({v / 1e9:.2f} GB)" for k, v in KITTI.items()))
        print("tumvi:", " ".join(TUMVI_ROOMS), "(1.4-1.8 GB each)")
        print("penncosyvio: as af bs bf (VI-sensor tar, 10.5 GB)")
        return 0
    if not args.root:
        ap.error("give --root or set VIO_DATA")
    root = Path(args.root)
    sequences = [d for d in args.datasets if d in EUROC]
    if "euroc" in args.datasets:
        sequences = list(EUROC)
    rooms = [d for d in args.datasets if d in TUMVI_ROOMS]
    if "tumvi" in args.datasets:
        rooms = list(TUMVI_ROOMS)
    named = ("euroc", "kitti", "tumvi", "penncosyvio")
    unknown = [
        d
        for d in args.datasets
        if d not in EUROC and d not in TUMVI_ROOMS and d not in named
    ]
    if unknown:
        ap.error(f"unknown dataset {unknown}")
    if sequences:
        print(f"EuRoC ({len(sequences)} sequences) -> {root / 'euroc'}")
        euroc(root, sequences)
    if "kitti" in args.datasets:
        print(f"KITTI odometry -> {root / 'kitti'}")
        kitti(root)
    if rooms:
        print(f"TUM-VI ({len(rooms)} rooms) -> {root / 'tumvi'}")
        tumvi(root, rooms)
    if "penncosyvio" in args.datasets:
        print(f"PennCOSYVIO -> {root / 'penncosyvio'}")
        penncosyvio(root)
    return 0


if __name__ == "__main__":
    sys.exit(main())
