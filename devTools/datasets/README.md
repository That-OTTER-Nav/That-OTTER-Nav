# devTools/datasets (development only)

Download, conversion and augmentation tooling for benchmark datasets. See [PLAN.md](../../PLAN.md), Phase 4.

- Candidates: EuRoC MAV, TUM-VI, KITTI, PennCOSYVIO, A-SVIO, AirMuseum (needs adaptation)
- Common format: images + CSV IMU + CSV ground truth + calibration YAML, in the EuRoC/ASL layout: see [FORMAT.md](FORMAT.md)
- Augmentation: synthetic FRC IMU streams from ground truth, AprilTag insertion from ground truth
- [imu_models.py](imu_models.py): the FRC/FTC IMU presets of [vio-core/imu-presets.json](../../vio-core/imu-presets.json) and a simulator that draws the same stream as vio-core's C++ one for a given seed. Tests: `python -m pytest devTools/datasets`

Large datasets live outside the repo, in the folder `$VIO_DATA` names (here `F:\vio-data`). [fetch_datasets.py](fetch_datasets.py) downloads EuRoC (only each sequence's ASL zip, out of ETH's per-environment archives, CRC-checked) and KITTI odometry there: `python devTools/datasets/fetch_datasets.py --root F:/vio-data euroc kitti`. [check_imu.py](check_imu.py) checks a EuRoC sequence's IMU against the raw Vicon/Leica tracker (rates, gaps, gyro and accelerometer fits, tracker clock offset). [run_sweep.py](run_sweep.py) runs `vioReplay` over every downloaded sequence (EuRoC in modes a and b, with and without bundle adjustment; KITTI 00-10 with and without) and writes `results.md` and `results.json`. The `vioconv` converters below keep their data in `devTools/datasets/data/`, which is git-ignored.

## Converters (`vioconv`)

```powershell
pip install -e devTools/datasets                    # or into devTools/sim/.venv
python -m vioconv list                              # sources, sizes, licenses
python -m vioconv fetch euroc_vicon_room1           # 6.0 GB bundle -> data/euroc/<source>/raw, bundle deleted
python -m vioconv euroc all                         # -> data/converted/euroc_<seq>
```

- **EuRoC MAV.** ETH now serves EuRoC from its Research Collection, one zip per environment
  (Vicon Room 1: 6.0 GB, Machine Hall: 12.7 GB), license *In Copyright – Non-Commercial Use
  Permitted*. Each bundle holds every sequence as a ROS bag and as an ASL zip; `unpack` keeps
  only the ASL data. EuRoC is already the layout of [FORMAT.md](FORMAT.md), so `convert` checks
  the sequence (every listed image present, rates, ground-truth coverage), hard-links the files
  (no second copy) and adds `photonvision.json`: source, license, baseline, camera metadata
  (MT9V034, mono, linear: `gamma: 1.0`) and the checks' results.
- **Converted so far:** V1_01_easy (2912 stereo pairs, 146 s), V1_02_medium (1710, 85 s),
  V1_03_difficult (2149, 107 s): cameras 20 Hz, IMU 200 Hz, Vicon ground truth 200 Hz covering
  97–99% of frames.
- **Tags in EuRoC.** `frcsim augment tags data/converted/euroc_V1_01_easy DST --layout auto
  --occlusion` places AprilTags on the room's real flat surfaces from stereo and inserts them with
  ground-truth poses (see `devTools/sim/README.md`, *Tags in real datasets*). On V1_01_easy
  (12 min): 8 tags on the room's walls, mats and boxes, drawn into 5631 of 5824 images; the stock
  detector finds them at 0.15 px mean corner error against the ground truth, missing 2–3 of 76
  decodable views.
- **How well tags stick to the real scene.** A tag is drawn from the ground-truth pose, so any
  ground-truth error makes it slide against the real surface. Measured by tracking real features
  around each tag and comparing with the motion the ground truth predicts for the tag's plane:
  0.25 px median over 50 ms, 1.2 px over 250 ms, 3.8 px over 1 s (about 1–2 cm at room
  distances). The same measurement on simulated data with exact poses gives 0.05–0.15 px. Shifting
  the ground-truth clock makes it worse in both directions (minimum at 0 ms), so this is EuRoC's
  pose error, not a time offset: no visible jitter, but tags and the real features disagree by up
  to ~1–2 cm over a second.
- **Limits.** A surface only a few cm in front of a tag (a board leaning on the mats it is
  mounted on) doesn't hide it: the occlusion margin (5 cm + 3%) is set so stereo noise doesn't hide
  visible tags.
