# devTools/datasets (development only)

Download, conversion and augmentation tooling for benchmark datasets. See [PLAN.md](../../PLAN.md), Phase 4.

- Candidates: EuRoC MAV, TUM-VI, KITTI, PennCOSYVIO, A-SVIO, AirMuseum (needs adaptation)
- Common format: images + CSV IMU + CSV ground truth + calibration YAML, in the EuRoC/ASL layout: see [FORMAT.md](FORMAT.md)
- Augmentation: synthetic FRC IMU streams from ground truth, AprilTag insertion from ground truth

Dataset files are stored under `devTools/datasets/data/`, which is git-ignored.
