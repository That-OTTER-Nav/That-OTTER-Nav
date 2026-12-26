# Dataset format (Phase 4 internal format)

Every dataset photonvision-vio uses, real or simulated, is converted to this layout. It is the
**EuRoC MAV / ASL** layout used by most VIO datasets and tools (EuRoC, TUM-VI, `evo`, Kalibr),
plus a few photonvision-vio files. Code that reads it: `EurocStereoReplay`
(`photon-core/.../vision/stereo/`); converters and the simulator write it.

```
<dataset>/
  mav0/
    cam0/                      left camera (the reference camera)
      data.csv                 "#timestamp [ns],filename"
      data/<timestamp>.png     8-bit grayscale (or BGR) images, or instead:
      data.mp4                 the same frames as one lossless intra-only H.264 video, in data.csv
                               order (the pre-rendered simulator library): 4:0:0 gray for mono,
                               RGB for color; `frcsim unpack DATASET` restores data/ (older or 16-bit
                               packs are FFV1 data.mkv)
      sensor.yaml              intrinsics, distortion, T_BS (body->sensor), rate, resolution
    cam1/                      right camera, same files
    imu0/                      optional (mode a needs no IMU)
      data.csv                 "#timestamp [ns],w_RS_S_x [rad s^-1],w_RS_S_y,w_RS_S_z,a_RS_S_x [m s^-2],a_RS_S_y,a_RS_S_z"
      sensor.yaml              noise densities, random walks, T_BS, rate
      heading.csv              optional: "#timestamp [ns],yaw [rad],yaw_rate [rad s^-1]", the device's fused
                               heading (FRC IMUs that report only yaw have this and no data.csv)
    state_groundtruth_estimate0/   optional
      data.csv                 "#timestamp [ns],p_RS_R_x [m],p_RS_R_y,p_RS_R_z,q_RS_w,q_RS_x,q_RS_y,q_RS_z[,v...,b_w...,b_a...]"
    odometry0/                 optional: wheel odometry of the chassis (WPILib robot frame)
      data.csv                 "#timestamp [ns],x [m],y [m],yaw [rad],vx [m s^-1],vy [m s^-1],omega [rad s^-1]"
                               (pose in the field frame; velocities measured, in the robot frame)
      sensor.yaml              T_BS: body (IMU) -> chassis frame, rate
  photonvision.json            photonvision-vio metadata (below)
  field.json                   optional: AprilTag field layout (WPILib AprilTagFieldLayout JSON)
  sim/                         simulated datasets only: scenario.yaml (resolved, with seed), manifest.json,
                               camera_poses.csv (exact world-from-optical pose per frame), validation.json
```

## Conventions

- **Timestamps:** integer nanoseconds, one clock for all sensors. A camera frame's timestamp is the
  middle of its exposure. Simulated data uses a clock starting at 0 or at 1 s.
- **Frames:** ground truth is the pose of the body (IMU) frame `S` in the world frame `R`, as in
  EuRoC. For FRC data, `R` is the WPILib field frame (origin at the blue alliance wall corner, x
  toward red, z up), so ground truth compares directly with `Pose3d` results.
- **Calibration:** `sensor.yaml` follows the EuRoC/Kalibr fields: `camera_model: pinhole`,
  `intrinsics: [fu, fv, cu, cv]`, `distortion_model: radial-tangential` (or `equidistant`),
  `distortion_coefficients`, `resolution: [w, h]`, `rate_hz`, and `T_BS` as a 4x4 row-major
  `data:` list. Radial-tangential may add `distortion_k3` and `distortion_rational: [k4, k5, k6]`,
  which together give OpenCV's 8-coefficient rational model (k1, k2, p1, p2, k3, k4, k5, k6).
- **Images:** PNG (or packed into a lossless H.264 `data.mp4`, bit-exact; Python readers use
  `frcsim.videostore.imread`, other tools need `frcsim unpack` first), lossless: one channel for mono cameras, BGR for color ones
  (`photonvision.json` `cameras.color`). In a heterogeneous pair (`stereo.matched: false`) the
  cameras can differ in resolution, intrinsics, color and shutter: each `camN/sensor.yaml` is its
  own, and `cameras.cam1` describes cam1. Stereo frames from a triggered pair share a timestamp; free-running
  cameras keep their own timestamps and are paired by `StereoSynchronizer`.

- **Angles:** yaw columns (`imu0/heading.csv`, `odometry0/data.csv`) are wrapped to [-pi, pi);
  take differences with wrap-around. Orientations in ground truth are quaternions.
- **Pixel coordinates:** `sensor.yaml` intrinsics use the OpenCV convention (the first pixel's
  center is (0, 0)). The AprilTag detector reports corners with pixel centers at +0.5; subtract
  0.5 before using its corners with these intrinsics (see devTools/sim/README.md, *Validation*).

## photonvision.json

```json
{
  "format": "photonvision-vio-dataset",
  "version": 1,
  "source": "isaac-sim | blender | euroc | tum-vi | penncosyvio | ...",
  "license": "license of the source data",
  "seed": 1234,
  "field_year": 2024,
  "stereo": {"trigger": "hardware | free-run", "baseline_m": 0.1},
  "imu_model": "name of the Phase 3 IMU preset used to synthesize imu0, or null",
  "notes": "free text: scenario, conditions, known issues"
}
```

The simulator adds `scenario`, `field_variant`, `tag_family`, `tag_size_m` (black-border edge),
`shutter`, `exposure_ms`, `drivetrain` and `cameras`; `frcsim augment` appends an `augmentations` list.
`cameras` describes the sensor and lens: `sensor` (preset name or null), `color` (`gray` or
`color`), `cfa` (Bayer order, color only), `bit_depth`, `gamma` (output transfer curve; 1 is
linear), `resolution`, and `lens` (`projection`, `hfov_deg`, `vignetting_power`, `blur_px`
[center, corner], `lateral_ca_px`, and `fit_error_px`, how far the calibration in sensor.yaml is
from the lens's ideal projection).

## Recordings made by the server

The VIO page's recordings (`VioRecorder`) are in this layout, with `imu_model` and `tag_size_m` from
the page, `field.json` when AprilTags were on, no ground truth, and these additions:

```
  live/config.json           the estimator's configuration (vio-core's LiveVio.h)
  live/results.jsonl         what it answered, one object per processed pair: LiveVio.h's, with
                             pairNs (the pair's timestamp in data.csv; its own timestampNs has the
                             learned time offset in it) and latencyMs (from capture to result)
  live/field_poses.csv       poses from robot code (PhotonVio.setFieldPose), as the estimator got them
                             before a pair; empty but for its header without any
  live/pairs.csv             "#timestamp [ns],left captured [ns],right captured [ns],left sequence,right sequence"
```

- Both images of a pair are filed under one timestamp, halfway between their capture times.
- The body is the IMU, or the robot when VIO ran on cameras only.
- `imu0` starts up to 1 s before the first pair, so that a replay can level itself in time.
- `imu0/sensor.yaml` has the noise of the IMU model chosen on the page, not of the actual device.
- `photonvision.json` has a `recording` object. It gets `seconds`, `pairs`, `dropped_pairs` and
  `imu_readings` at the end, so without them the recording was cut off. The last image files may then
  be empty; vio-core skips those.

`seed` (and the scenario files it refers to) must reproduce the dataset exactly. Dataset files are
git-ignored (`devTools/datasets/data/`); only converters, scenario definitions and small test
fixtures are committed.
