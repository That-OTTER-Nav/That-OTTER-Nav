# devTools/datasets (development only)

Download, conversion and augmentation tooling for benchmark datasets. See [PLAN.md](../../PLAN.md), Phase 4.

- Candidates: EuRoC MAV, TUM-VI, KITTI, PennCOSYVIO, A-SVIO, AirMuseum (needs adaptation)
- Common format: images + CSV IMU + CSV ground truth + calibration YAML, in the EuRoC/ASL layout: see [FORMAT.md](FORMAT.md)
- Augmentation: synthetic FRC IMU streams from ground truth, AprilTag insertion from ground truth
- [imu_models.py](imu_models.py): the FRC/FTC IMU presets of [vio-core/imu-presets.json](../../vio-core/imu-presets.json) and a simulator that draws the same stream as vio-core's C++ one for a given seed. Tests: `python -m pytest devTools/datasets`

Large datasets live outside the repo, in the folder `$VIO_DATA` names (here `F:\vio-data`). [fetch_datasets.py](fetch_datasets.py) downloads EuRoC (only each sequence's ASL zip, out of ETH's per-environment archives, CRC-checked) and KITTI odometry there: `python devTools/datasets/fetch_datasets.py --root F:/vio-data euroc kitti`. [check_imu.py](check_imu.py) checks a EuRoC sequence's IMU against the raw Vicon/Leica tracker (rates, gaps, gyro and accelerometer fits, tracker clock offset). [run_sweep.py](run_sweep.py) runs `vioReplay` over every downloaded sequence (EuRoC in modes a and b, with and without bundle adjustment; KITTI 00-10 with and without) and writes `results.md` and `results.json`. Small local data can still go in `devTools/datasets/data/`, which is git-ignored.
