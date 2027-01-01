# Phase 3 status: VIO core in C++

Status of the stereo VO/VIO core. Most results come from synthetic data (a rendered room and simulated IMUs). The first real dataset, EuRoC MH_01, is under [Real data](#real-data-euroc-mh_01).

| Step | Status | Where |
|---|---|---|
| 1. Characterize Stereo_VO | ✅ | [STEREO_VO_PORT.md](STEREO_VO_PORT.md) |
| 2. Port to vio-core, replay runner | ✅ except bundle adjustment (decision pending) | `vio/frontend`, `vio/motion`, `StereoOdometry`, `vio/replay`, `vioReplay` |
| 3. KITTI / EuRoC baseline | ✅ swept: all EuRoC, KITTI 00-10 | The port matches Stereo_VO on KITTI 00, with and without BA. Data in `F:\vio-data` (`$VIO_DATA`), fetched by [devTools/datasets/fetch_datasets.py](../devTools/datasets/fetch_datasets.py) |
| 4. IMU model library | ✅ (most noise numbers still unverified) | [imu-presets.json](imu-presets.json), `vio/imu/Imu.h`, [devTools/datasets/imu_models.py](../devTools/datasets/imu_models.py) |
| 5. Mode b ESKF, heading-only path | ✅ | `vio/fusion/Fusion.h`: `Eskf`, `PoseFilter` |
| 6. AprilTag absolute updates | ✅ | `UpdateFieldPose` in both filters; in mode b a lone tag with an ambiguous pose corrects only the position, with the gyro's yaw (`UpdateFieldPosition`; `vioReplay --tag-gyro-yaw 0` drops such tags, `1` also does this for any yaw worse than 1°) |
| 7. IMU transport | ✅ in C++; the robot-side NT publisher is Phase 6 | `vio/transport/ImuTransport.h` |
| 8. Mode c | ✅ | `vio/fusion/VisionMeasurement.h` |
| 9. RK3588S optimization | ⏸ deferred until there's a baseline to optimize against | |

> This page is a record of the work on VIO. Each result is from the build of its day, whose commit was mostly not recorded, and was not measured again. Current results, with the commit they were measured with: [BENCHMARKS.md](../devTools/bench/BENCHMARKS.md).

## Live-data audit and filter fixes (2026-12-25)

The method, evidence and rejected ideas are in [docs/vio-methods.pdf](docs/vio-methods.pdf). In short:

- Replay starts without ground truth (`--gt-start` restores the old start) and levels itself only on past readings. A test replays a recording with the future and the ground truth removed and requires identical poses.
- Moving into the field frame now rotates the velocity's cross-covariances too. Before, the covariance became invalid and tagged runs could diverge (PennCOSYVIO bs: 16.5 m).
- Tags may be 1 cm and 1° out of place, propagated through PnP.
- After 5 rejected tags in a row that agree with each other, the filter re-anchors on them, and relearns tilt, velocity and accelerometer bias if they disagree with its vertical.
- The camera's time offset is a filter state, learned only while moving and relearned when the filter is lost. It is near-constant by design: random per-frame lag can't be repaired by it, so images need capture timestamps.

Tables below this section were measured before these changes. Current numbers: [BENCHMARKS.md](../devTools/bench/BENCHMARKS.md).

## IMU presets

`imu-presets.json` is read by both the C++ simulator and the Python dataset tools. The same seed gives the same stream in both, and on MSVC and GCC: a test pins identical golden values in C++ and pytest.

| Preset | Device | Reports | Notes |
|---|---|---|---|
| `systemcore` | Limelight SystemCore onboard IMU | raw gyro and accel, fused yaw and quaternion, 400 Hz, timestamped | Rate, ranges and outputs from Limelight's spec sheet (6-15-2025 alpha) and WPILib's HAL. **The IMU part is not published**, so its noise is assumed for the class. |
| `pigeon2`, `pigeon3` | CTRE Pigeon 2.0 and 3.0 | raw and fused | 400 Hz since 2026-12-28, for SystemCore's CAN FD (assumed); results from before that date used 100 Hz. Pigeon 2: ranges, resolution and yaw drift from the User's Guide (rev 1.2) |
| `pigeon1` | CTRE Pigeon (v1) | raw and fused, not timestamped | Drift from the Pigeon 2 guide's comparison table |
| `navx-mxp` | Kauai navX-MXP | raw and fused | MPU-9250, 4–200 Hz, ~1°/min drift from the datasheet |
| `navx2-mxp` | navX2-MXP | raw and fused | ISM330DHCX |
| `navx3` | Studica navX3-CAN | raw and fused | Added 2026-12-28 at 400 Hz. The device goes to 1000 Hz, but Studica limits it to 200 Hz on SystemCore for now. Noise not published: the navX2's is assumed |
| `canandgyro` | Redux Canandgyro | raw and fused | |
| `adxrs450` | ADXRS450 (single-axis) | z rate only | Heading-only path |
| `adis16448`, `adis16470` | Analog Devices FRC IMU boards | raw | EuRoC's IMU is an ADIS16448 |
| `pinpoint` | goBILDA Pinpoint (FTC) | fused heading only | Heading-only path |
| `ideal` | noise-free | everything | For tests |

Every model field has provenance: `kind` (datasheet, vendor, dataset, derived, assumed), `verified`, and a source. `verified: true` only where the number was read from the cited document this session: the SystemCore spec sheet, the Pigeon 2 guide and the navX-MXP datasheet. The chip-datasheet noise densities (MPU-9250, ISM330DHCX, ADXRS450, ADIS16448/16470) are quoted from secondary sources because the vendor sites timed out, and are marked `verified: false`. Real numbers should come from Allan variance on real units.

WPILib 2027 drops the SPI IMUs (ADXRS450, ADIS16448, ADIS16470) and SystemCore has no SPI port. Their presets stay for older robots and for EuRoC.

## Filters

- **Eskf (mode b):** 15 error states (position, velocity, attitude, gyro bias, accel bias) plus a cloned pose (6). VO motion is a relative-pose update against the clone. Gravity alignment at rest, AprilTag field poses gated by Mahalanobis distance (χ², 6 dof), and re-anchoring after 5 rejections in a row.
  - Gyro scale and misalignment errors are not states. They enter as attitude process noise in proportion to the turn rate: per gyro axis for scale, across the turn axis for misalignment.
  - Without this, a 0.3 % scale error at 1 rad/s is 20 times the gyro bias and the NEES was 400+.
- **PoseFilter (mode a and the heading-only path):** VO motion drives the pose. Fused yaw from a heading-only IMU corrects it, with the device's yaw offset as an extra state. Same tag updates.
- **Mode c:** `ToVisionMeasurement` projects the pose covariance onto x, y and heading std devs for `SwerveDrivePoseEstimator.AddVisionMeasurement`.

## Results on synthetic data

The filter numbers are identical on Windows (MSVC), Linux amd64 and Linux arm64 (GCC 13, arm64 under QEMU).

| Check | Result |
|---|---|
| VO on the rendered room, 4.4 m | 0.43–0.50 % max error, no PnP failures |
| **Exit: mode b beats mode a** (60 s, 6 seeds, RMS) | Heading: 0.45–0.60° against 2.90° VO-only, for SystemCore, Pigeon 2 and navX2. Position, VO steady: about equal (0.30–0.33 m against 0.28 m). Position, VO dropouts (0.5 s every 6 s): **0.31–0.34 m against 1.04 m**. |
| ESKF consistency | Pose NEES 5.7 (6 = consistent) |
| **Exit: graceful tag occlusion** (tags hidden 20 s) | 0.03 m before, worst 0.21 m while hidden, 0.10 m after tags return |
| Heading-only path (Pinpoint, Pigeon 2 fused yaw) | 0.21–0.33° heading error against 3.43° VO-only after 60 s |
| **Exit: mode c beats wheel odometry** (WPILib `SwerveDrivePoseEstimator`, 5 % wheel error + slip, 30 s) | 0.066 m RMS against 0.159 m |
| Replay of a synthetic EuRoC-layout dataset | VO ATE 0.7–0.8 cm, VIO 1.1 cm over 4.4 m |

**Why mode b doesn't beat mode a on position when the VO never fails:** with each frame's VO noise independent, long-run displacement is known only from summing VO steps. The IMU can't observe absolute velocity, so it can't shrink that random walk. It wins on heading, which the gyro measures directly, and whenever the VO loses track. On real cameras, frame-to-frame VO errors are correlated (pixel noise in one frame affects two motions in opposite directions), so the real comparison waits for step 3.

## Real data: KITTI 00 (the port against the original)

`vioReplay F:/vio-data/kitti/dataset/sequences/00`, 4,541 frames, VO only (KITTI odometry has no IMU). Drift is KITTI's own metric (100–800 m segments).

| | Stereo_VO (published) | vio-core | vio-core time (Windows desktop) |
|---|---|---|---|
| PnP only: drift / rotation | 1.73 % / 0.65°/100 m | **1.77 % / 0.66°/100 m** | 12.1 ms/frame |
| PnP only: ATE | 14.8 m | 15.9 m | |
| PnP + BA (`--ba`): drift / rotation | 0.98 % / 0.39°/100 m | **0.98 % / 0.39°/100 m** | 27.4 ms/frame (BA 16.8) |
| PnP + BA: ATE | 4.7 m | 5.5 m | |

The port reproduces the original, bundle adjustment included: 0 window restarts, 137 stereo factors per frame. GTSAM 4.3.0 is built without Boost or TBB, against WPILib's Eigen 3.5 ([third_party/build_gtsam.sh](third_party/build_gtsam.sh)).

## Real data: EuRoC MH_01

`vioReplay F:/vio-data/euroc/MH_01_easy`: 3,660 stereo frames (752×480, 20 Hz), ADIS16448 at 200 Hz. The run starts at the first ground-truth pose; ATE uses SE(3) Umeyama alignment and RPE 1 s windows.

| Mode | ATE RMSE | RPE 1 s (translation / rotation) | Drift | PnP failures | ms/frame (Windows desktop) |
|---|---|---|---|---|---|
| a: VO only | 0.143 m | 0.0144 m / 0.186° | 2.79 % | 5 | 7.6 |
| b: VIO, `--imu-noise-scale 10` | **0.088 m** | 0.0154 m / **0.109°** | 3.00 % | 5 | 7.8 |
| b: VIO, `--imu-noise-scale 30` | 0.090 m | 0.0144 m / 0.106° | 2.78 % | 5 | 7.4 |
| b: VIO, datasheet IMU noise (scale 1) | 0.184 m | 0.0247 m / 0.143° | 4.31 % | 5 | 8.4 |

Mode b beats mode a on ATE (38 % lower) and rotation drift, and ties on translation drift, as it did on synthetic data.

What it took:
- **Bias priors.** MH_01 starts with a 0.079 rad/s gyro bias and a 0.14 m/s² accel bias (from the ground truth's bias columns). With the old priors (0.001 rad/s, 0.05 m/s²), the filter gated out 3,654 of 3,660 VO updates and diverged. A `sensor.yaml` gives no bias range, so replay now starts wide: 0.1 rad/s and 0.2 m/s².
- **IMU noise.** EuRoC's `sensor.yaml` densities are static calibration values. On a flying MAV, vibration adds far more noise, and other VIO systems inflate these values for EuRoC too. Too little IMU noise and the VO is rejected; too much and the IMU stops helping. 10–30× is the flat region here. For FRC robots the right scale is a per-robot tuning value until Allan variance on a running robot gives a number.
- **Checks along the way** (not changes): IMU-only integration with the ground-truth biases stays within 1.6 cm over 1 s; the camera-to-body rotation is right to 0.1°; the camera-IMU time offset is zero; VO scale is 1 % short and its per-frame translation error is 0.6–0.8 mm.

With bundle adjustment, at Stereo_VO's KITTI settings, MH_01 gets worse:

| Mode a on MH_01 | ATE RMSE | RPE 1 s | Drift |
|---|---|---|---|
| PnP only | 0.143 m | 0.0144 m / 0.186° | 2.79 % |
| BA, KITTI settings (PnP 2 px, gate 5 px, lag 10) | 0.281 m | 0.0652 m / 0.422° | 8.44 % |
| BA, PnP 0.5 px, gate 2 px | **0.108 m** | 0.0227 m / 0.172° | 4.11 % |
| BA, lag 5 | 0.302 m | 0.0724 m / 0.467° | 8.82 % |
| Mode b, BA (KITTI settings), IMU noise ×10 | 0.122 m | 0.0494 m / 0.229° | 7.04 % |

Over the first 600 frames BA helps (rotation RPE 0.16°/s against 0.40°/s); its errors come in bursts later on (10–45 cm in a second where PnP is off 1–2 cm, mostly 162–177 s). On exact projections the BA is exact ([SlidingWindowBATest](src/test/native/cpp/SlidingWindowBATest.cpp)), so this is how the EuRoC measurements meet KITTI-tuned settings: a 752×480 camera on a drone that turns fast, against a car's 1241×376 camera going forward. On the rendered room BA is also worse than PnP (2.5 cm against 1.35 cm RMS). `bundle_adjustment` stays off by default until tuning on EuRoC (and FRC-like footage) finds settings that help there.

## Sweep: all of EuRoC and KITTI 00-10 (2026-12-22)

[devTools/datasets/run_sweep.py](../devTools/datasets/run_sweep.py), 66 runs, every one exiting cleanly; outputs in `F:\vio-data\results\sweep-2026-12-22`. Mode b uses IMU noise ×10; BA uses the KITTI settings.

**KITTI** (KITTI drift %, 100-800 m segments). The BA column is within ±0.1 of Stereo_VO's published per-sequence figures (0.98, 40.8, 0.98, 0.93, 1.21, 0.82, 0.93, 0.65, 1.39, 1.08, 0.66):

| | 00 | 01 | 02 | 03 | 04 | 05 | 06 | 07 | 08 | 09 | 10 |
|---|---|---|---|---|---|---|---|---|---|---|---|
| PnP only | 1.77 | 46.6 | 1.61 | 1.56 | 1.55 | 1.53 | 1.81 | 1.97 | 1.66 | 1.59 | 0.74 |
| PnP + BA | 0.98 | 41.8 | 0.95 | 0.91 | 1.15 | 0.81 | 0.95 | 0.74 | 1.38 | 1.16 | 0.63 |

01 (highway, few close features) fails in both, as in the original.

**EuRoC** (ATE RMSE, m; PnP failures in brackets, out of 1,700-3,700 frames), after the filter fix below (first sweep's diverged runs in brackets):

| Sequence | a: VO | b: VIO | a + BA | b + BA |
|---|---|---|---|---|
| MH_01_easy | 0.143 (5) | **0.088** | 0.281 | 0.130 |
| MH_02_easy | 0.269 (81) | **0.044** | 0.238 | 0.167 |
| MH_03_medium | 0.207 (2) | **0.077** | 0.342 | 0.252 |
| MH_04_difficult | 0.631 (5) | **0.104** | 0.460 | 0.291 |
| MH_05_difficult | 0.365 (9) | **0.136** | 0.306 | 0.240 |
| V1_01_easy | 0.247 (133) | **0.048** | 0.195 | 0.069 |
| V1_02_medium | 0.151 (168) | **0.042** (was 431 m) | 0.216 | 0.064 |
| V1_03_difficult | 1.28 (758) | **0.111** (was 8.6 km) | 1.28 | 0.344 |
| V2_01_easy | 1.42 (1,008) | 0.735 | **0.651** | 0.745 |
| V2_02_medium | 4.04 (1,436) | 0.526 | 2.17 | **0.396** |
| V2_03_difficult | 4.53 (1,743) | **4.33** (was 13.9 km) | 7.65 | 5.03 |

All of EuRoC is one drone (a MAV), so it is a harder case than a robot on carpet: fast turns and, in the V2 room, aggressive flight in dim light.

## More datasets: TUM-VI and PennCOSYVIO (2026-12-23)

Handheld rigs instead of a drone: TUM-VI's six rooms (fisheye stereo, BMI160) and PennCOSYVIO's
four walks (VI-sensor, ADIS16448, AprilTag ground truth to ~10 cm). Converted with
[devTools/datasets](../devTools/datasets/README.md); outputs in `F:\vio-data\results\more-2026-12-23`.
ATE RMSE, m:

| Sequence | a: VO | b: VIO | a + BA | b + BA |
|---|---|---|---|---|
| TUM-VI room1 | 2.08 | **0.245** | 3.09 | 0.270 |
| room2 | 1.26 | 0.145 | 0.530 | **0.132** |
| room3 | 0.831 | **0.116** | 0.797 | 0.183 |
| room4 | 1.78 | **0.143** | 0.747 | 0.149 |
| room5 | 3.95 | 0.274 | 3.21 | **0.268** |
| room6 | 0.186 | **0.131** | 0.212 | 0.173 |
| PennCOSYVIO af | 6.54 | **0.563** | 9.32 | 0.614 |
| as | 1.05 | **0.695** | 0.898 | 1.12 |
| bf | 3.50 | 0.538 | 6.60 | **0.409** |
| bs | 1.51 | **0.768** | 3.03 | 0.976 |

Mode b beats mode a on all ten. BA helps VO alone on only 4 of 10 and mode b on 3, so the open
question of BA for FRC stays open. TUM-VI's VO still loses PnP on 3–26% of frames (room6 least,
room5 most): fisheye images at 512x512, dark, with fast handheld turns.

Two fixes came out of these runs:

1. **Fisheye rectification.** OpenCV's fisheye stereo rectification kept almost the whole view
   (TUM-VI: 153 deg across 512 px, a 62 px focal length), leaving ~2 px of disparity at 3 m. The
   rectifier now keeps the lenses' own focal length (190 px, ~107 deg). Room1's PnP failures fell
   from 631 to 450. Pinhole cameras (EuRoC, PennCOSYVIO, KITTI) are unaffected.
2. **Recovery resets velocity only.** After 5 rejected VO motions in a row the filter recovers.
   It used to also reset the bias and attitude uncertainty and take that motion's rotation. On
   PennCOSYVIO as, a recovery just before a 120 deg turn let the next few motions drag the gyro
   bias 1.5 deg/s off, which left a permanent 12 deg heading error (2.88 m ATE). Biases do not
   move while the filter coasts and the attitude comes from the gyro, so recovery now keeps both
   and resets only velocity and position: as 2.88 → 0.695 m. (Also tried: reopening attitude
   uncertainty, worse everywhere; refusing to recover when VO's rotation disagrees with the gyro,
   no help on as and af + BA diverged.)

   EuRoC with this change (from the table above): b + BA improves on MH_01 (0.130 → 0.124),
   MH_04 (0.291 → 0.187), MH_05 (0.240 → 0.223) and V1_03 (0.344 → 0.242); V2_02 b + BA goes
   0.396 → 0.430; the rest are unchanged except **V2_01, which gets worse: 0.735 → 2.03 m in b and
   0.745 → 2.01 m in b + BA**. Its error builds while VO is blind (1,008 PnP failures) and coasting
   overshoots; the old bias reset happened to help there. V2 is the room where VO fails, so this
   stays an open item with the other V2 VO failures rather than a reason to keep the old reset.

## Ablation study: ORB-SLAM3 and Basalt ideas (2026-12-23)

Full results, costs and board picks: [ABLATION.md](../devTools/bench/ABLATION.md). The recommended
stack has 31 % of mode b's error above at about 75 % of its time. It is now the default. The
other tables in this file were measured before that, with what `vioReplay --baseline` runs; KITTI
replays still use those settings. The study explains three problems recorded here:

1. **The V2 room was mostly a calibration problem.** The right camera sits about 0.21 degrees in
   pitch from its published calibration, which put stereo matches outside the 1.5 px row limit.
   `stereo_autocal` learns it: V2_01 2.03 to 0.064 m, V2_02 0.53 to 0.12 m. V2_03 remains hard.
2. **The near-field blind spot** came from optical flow not reaching large disparities.
   `stereo_rescue` searches along the row instead.
3. **A camera at rest could keep only features without depth** and never look for new ones (MH_01).
   `refresh_depthless` replaces them.

### Is the IMU data sound?

EuRoC's ground truth is not the IMU: `state_groundtruth_estimate0` is a batch least-squares fit of the external tracker (Vicon in V1/V2, a Leica laser tracker in the Machine Hall) together with the IMU. [check_imu.py](../devTools/datasets/check_imu.py) checks the IMU against the raw tracker instead, which never saw the IMU:

| | Result |
|---|---|
| IMU stream, all 11 | 200 Hz, no gaps, no samples out of order, nothing near the ADIS16448's range |
| Gyro vs Vicon angular rate (6 Vicon sequences) | R² 0.93-0.99, residual 0.047-0.055 rad/s |
| Accelerometer vs tracker specific force | R² 0.88-0.96 in the Vicon rooms; 0.34-0.93 in the Machine Hall, where the Leica gives position only, at 20 Hz |
| Ground truth vs raw tracker | 2-24 mm |
| Tracker clocks | Leica 134-214 ms behind the IMU, V2 Vicon about 200 ms ahead, V1 Vicon within 40 ms. EuRoC's batch fit estimated these; anyone comparing against raw tracker data has to as well. |

The IMU is sound. On its own it still drifts metres within seconds, as every MEMS IMU does, which is why the filter leans on VO and estimates the biases as states.

### What made mode b diverge, and the fix

Mode b is an error-state Kalman filter (`Eskf`) that integrates the IMU's gyro and accelerometer at 200 Hz, with gyro and accelerometer biases as states, and takes each VO motion as a relative-pose update (stochastic cloning) behind a χ² gate. A per-frame trace (`vioReplay --trace`) of V1_02 showed:

1. The drone sits on the floor for 4 s. Of about 700 tracked features only about 15 get stereo depth: most of the view is closer than the stereo search reaches. PnP fails every frame and the filter coasts on the IMU, with nothing to correct the biases: 3 m/s of phantom speed after 3 s.
2. Once VO works again, every motion disagrees with the filter's velocity and fails the gate. The filter had a re-anchor for repeated rejections of AprilTag poses but none for VO motions, so it never came back.

Fixes (in [Fusion.h](src/main/native/include/vio/fusion/Fusion.h)):
- **Recovery:** after `relocalize_after_rejections` (5) VO rejections in a row, the filter takes its velocity from the VO motion, reopens velocity, bias and attitude uncertainty, and applies the motion. Position keeps the drift already accumulated.
- **Stationary updates** (`UpdateStationary`, `StationaryDetector`): zero velocity and zero turn rate (learning the gyro bias). Used only while VO is blind, when the tracked features do not move in the image (`VoFrame::median_flow_px` under 0.5 px; needs no stereo depth) or the IMU is quiet. While PnP works, VO's own motion holds the velocity. A first version also used image stillness with PnP working, and it fired 495 times on MH_01, where slow flight past distant features moves them under a pixel; MH_01 went from 0.088 to 1.08 m. Hence the VO-blind condition. The IMU-only detector never fires on EuRoC (the rotors make the drone vibrate on the floor about as much as in flight); it is there for a robot sitting with its motors off.

Since addressed by options in the [ablation study](#ablation-study-orb-slam3-and-basalt-ideas-2026-12-23): the near-field stereo blind spot (a robot against a wall or another robot) and most of the V2 room's VO failures. Open then: testing mode b with the EuRoC IMU degraded by the simulator to look like a Pigeon 2 or SystemCore.

### Is the VO uncertainty right? (NIS)

NIS is a VO motion's disagreement with the IMU prediction, in units of the uncertainty the filter expects for it. With honest uncertainties it follows χ²(6): mean 6, median 5.35, 95 % of updates between 1.24 and 14.4, and 0.01 % past the gate (27.9). Measured over all VO updates, 10 sequences (V2_03 left out):

| Filter IMU noise | Mean | Median | In the 95 % band | Past the gate | ATE |
|---|---|---|---|---|---|
| datasheet (×1) | 3.9-6.8 | 1.8-3.5 | 59-73 % | 0.3-3.5 % | 0.10-1.04 m |
| ×10 (the sweep's setting) | 0.9-2.1 | 0.6-1.3 | 20-50 % | 0.0-0.6 % | 0.04-0.73 m |

1. **With datasheet IMU noise the average is about right, but the shape is wrong:** most updates disagree less than expected (median about half of χ²'s), and 30-300× too many disagree past the gate. VO's covariance does not follow each frame's quality: it is too large on good frames and too small on bad ones.
2. **The ×10 setting has a physical cause:** on the floor with rotors spinning, the gyro's standard deviation is 0.017-0.046 rad/s at 200 Hz, about 12× the ADIS16448's 1.7e-4 rad/s/√Hz noise density. EuRoC's vibration, not sensor noise. ×10 makes the filter's predicted uncertainty too large (mean NIS about 1), so the gate almost never fires, and ATE is better on 9 of 10 sequences.
3. Adapting VO's covariance from a running average of NIS would fix the mean, which is not the problem. Next: find which frames make the tail (rotation or translation, inliers, features, depth) and make PnP's covariance follow them.

### Mode b on FRC IMUs (EuRoC's IMU degraded)

`vioReplay --degrade-imu NAME` replaces EuRoC's ADIS16448 readings with what preset NAME would have read on the same flight (`ImuDegrader`): averaged down to the device's rate, the device's scale, misalignment and bias errors, only the noise and bias drift it has beyond the ADIS16448, its quantization, and optionally a mount error the filter is not told about (`--mount-error-deg`). The real recording's vibration stays in. The filter gets the device's noise figures, or the ADIS16448's where those are larger (the readings are never quieter than the source), and a wide initial bias. A control run degrading the ADIS16448 to itself matches the undegraded run (MH_01 0.0889 vs 0.0880 m).

Settings frozen (none changed for these runs); 8 sequences × 3 seeds, median ATE per sequence (m). VO alone for reference: 0.143, 0.269, 0.207, 0.631, 0.365, 0.247, 0.151, 1.281.

| Device | Filter IMU noise | MH_01 | MH_02 | MH_03 | MH_04 | MH_05 | V1_01 | V1_02 | V1_03 | Worst run |
|---|---|---|---|---|---|---|---|---|---|---|
| ADIS16448 (control) | ×10 | 0.089 | 0.043 | 0.075 | 0.103 | 0.133 | 0.054 | 0.048 | 0.123 | 0.137 |
| SystemCore | ×10 | 0.088 | 0.044 | 0.077 | 0.112 | 0.138 | 0.056 | 0.073 | 0.146 | 0.153 |
| Pigeon 2 | ×10 | 0.086 | 0.065 | 0.080 | 0.114 | 0.140 | 0.054 | 0.155 | 0.218 | 0.278 |
| navX-MXP (filter told the device's figures) | ×10 | 0.085 | 0.058 | 0.078 | 0.136 | 0.127 | 0.059 | 0.159 | 0.170 | 0.175 |
| Pigeon 2, 2° mount error (same) | ×10 | 0.119 | 0.107 | 0.132 | 0.129 | 0.166 | 0.104 | 0.321 | 0.356 | 0.468 |
| ADIS16448 (control) | ×1 | 0.166 | 0.107 | 0.487 | 0.177 | 0.189 | 0.595 | 0.135 | 0.187 | 0.598 |
| SystemCore | ×1 | 0.119 | 0.097 | 0.123 | 0.168 | 0.161 | 0.083 | 0.092 | 0.191 | 0.194 |
| Pigeon 2 | ×1 | 0.122 | 0.179 | 0.882 | 0.167 | 0.228 | 0.081 | 0.466 | 0.551 | 0.993 |

1. **Nothing diverges** on any device, seed or mount error.
2. **The 100 Hz devices (Pigeon 2, navX) lose on the fast V1_02 and V1_03 flights**, 2-3× the 200-400 Hz devices, and tie VO there; elsewhere they match the ADIS16448. SystemCore (kept at the source's 200 Hz; its 400 Hz cannot be made from 200 Hz data) matches it everywhere.
3. **A 2° mount error costs 20-100 %**, the most of anything here: the IMU-to-camera rotation matters more than the IMU's grade.
4. **Datasheet noise (×1) is fragile:** even the control swings 3-5× between seeds and away from the undegraded run, and the Pigeon 2 loses to VO on MH_03 and V1_02. ×10 is stable. ×10 was chosen on these same sequences, though: no EuRoC data is held out any more, so the real test of these settings is FRC data (simulated and the Orange Pi rig).
5. The presets' datasheet figures are optimistic for this purpose: on paper the Pigeon 2 and SystemCore are quieter than the ADIS16448, so degrading mostly changes the rate, the scale and misalignment errors, and the quantization.

### With measured FRC vibration (`--vibration swerve`)

The runs above keep the drone's vibration, which is gentler than a robot's: FRC logs (devTools/datasets README, *IMU characterization*) show the accelerometer carries ~3.1 m/s² RMS per horizontal axis and ~6.4 m/s² vertical while driving, over 4-22 Hz, with a log-normal spread of 0.2 between robots. `--vibration swerve` adds that to the degraded accelerometer, level in the world (ground-truth attitude), full strength above 0.3 m/s and none at rest, a different robot per seed. The filter's accelerometer noise gets the same level, as white noise with the same per-sample spread at the device's rate; `--imu-noise-scale` then stands only for the drone's own vibration. The gyro gets none: the logs record only yaw. Median ATE (m) over 3 seeds, filter IMU noise ×1 (no tuning):

| Device | MH_01 | MH_02 | MH_03 | MH_04 | MH_05 | V1_01 | V1_02 | V1_03 | Median | Worst run |
|---|---|---|---|---|---|---|---|---|---|---|
| SystemCore (LSM6DSV32X datasheet) | 0.132 | 0.110 | 0.131 | 0.180 | 0.209 | 0.107 | 0.089 | 0.256 | 0.131 | 0.320 |
| Pigeon 2 | 0.113 | 0.119 | 0.129 | 0.179 | 0.217 | 0.098 | 0.092 | 0.346 | 0.127 | 0.414 |
| Pigeon 3 (estimated preset) | 0.115 | 0.113 | 0.113 | 0.176 | 0.210 | 0.097 | 0.093 | 0.352 | 0.126 | 0.430 |
| Canandgyro | 0.114 | 0.112 | 0.115 | 0.177 | 0.210 | 0.097 | 0.094 | 0.353 | 0.126 | 0.430 |
| navX-MXP | 0.122 | 0.123 | 0.102 | 0.190 | 0.179 | 0.121 | 0.081 | 0.382 | 0.129 | 0.456 |
| Pigeon 2, 2° mount error (×10) | 0.140 | 0.152 | 0.144 | 0.207 | 0.209 | 0.130 | 0.224 | 0.489 | 0.169 | 0.500 |

1. **×1 and ×10 now agree** (median 0.124-0.133 m either way): the measured vibration sets the accelerometer noise, so the hand-tuned factor no longer matters for it.
2. **Mode b still beats VO alone on all 8 sequences**, no run needs a recovery, and none diverges. Vibration costs about 0.04 m of median ATE over the drone's own.
3. **The devices are within 5 % of each other.** The robot's vibration and the IMU mount matter far more than the IMU grade. On the fastest flight (V1_03) the 200 Hz SystemCore is best (0.26 vs 0.35-0.38 m).

### Datasheets against robots: where the Canandgyro and Pigeon 3 land

The vendors publish only drift figures (no noise density, bias stability or latency), so drift is compared with drift. Robot figures are heading drift while still from FRC logs (vioconv imu):

| Device | Vendor or datasheet | Measured on robots | Measured ÷ vendor in-motion figure |
|---|---|---|---|
| Pigeon 2 | 0.4 °/min in motion, 0.12 °/hr still | 0.078 °/min (3467), 0.84 °/min (2151) | 0.2-2.1× |
| navX-MXP | ~1 °/min | 0.054-0.16 °/min | 0.05-0.16× |
| ADIS16470 | 8 °/hr bias stability (0.13 °/min) | 1.38 °/min (no auto re-zero; warm-up after WPILib's 4 s calibration) | ~10× |
| Pigeon 3 | 0.11 °/min in motion, 0.007 °/hr still, 0.6 °/min boot into motion (CTRE product page) | none yet | estimated 0.02-0.23 °/min |
| Canandgyro | 0.25 °/min in motion (2.5 min, 20 °C), 0.2 °/hr still (Redux docs) | none yet | estimated 0.05-0.53 °/min |

The estimates apply the Pigeon 2's ratio: like the Pigeon 3 and Canandgyro, it re-zeroes its bias when still, and its vendor figure is the same in-motion metric. Two cautions: the Pigeon 2 alone varies 10× between two teams, more than the vendors' gaps between devices; and the vendors test differently (CTRE "to simulate FRC conditions", Redux a 2.5-minute run at 20 °C, each against an unnamed competitor). For mode b none of this shows up (table above): the filter uses the raw gyro and estimates its bias, so fused-heading drift matters to code that uses the device's own yaw. Measured angle random walk is at or below the datasheets (navX 0.3-0.6× its MPU-9250's, ADIS16470 0.76×): the logged yaw is the device's filtered output.

**SystemCore now uses ST's LSM6DSV32X datasheet** (DS13511 rev 2, Table 3): 2.8 mdps/√Hz gyro and 80 µg/√Hz accelerometer noise in high-performance mode, 70 mdps/LSB at ±2000 dps, ±0.3 % gyro sensitivity tolerance, and a ±1 dps zero-rate level after factory calibration (±12 mg zero-g). Whether SystemCore's firmware removes the zero-rate level at boot is not published, so the preset keeps the part's figure. A filter starting in motion takes most of a minute to learn a 1 dps bias from VO alone, so the fusion test now starts with the robot still for 5 s (disabled before a match); stationary updates learn the bias, and `Eskf::ResetPose` moves to the start pose keeping it.

Findings from the sweep:
1. **Mode b is the best mode** on all five Machine Hall sequences and all three V1 sequences, by 1.6-12× over VO, and no run diverges.
2. **The front end fails often in the V2 room:** up to 1,743 of 1,922 frames on V2_03. A lower FAST threshold (10) and fewer required inliers (12) cut V2_01's failures from 1,008 to 142, but ATE does not improve consistently, and looser RANSAC thresholds make MH_01 worse. Not a one-setting fix. The V2 room is set aside as a known front-end problem; tuning focuses on the sequences closer to FRC driving.
3. **BA on EuRoC:** for VO it helps where the front end struggles (V2_01 1.42 → 0.65 m, V2_02 4.04 → 2.17 m) and hurts where it does not (MH_01, MH_03). With the IMU it is worse than without on every sequence but V2_02. Its PnP threshold of 2 px is part of that.

## Tests

`viocoreTest`: 43 GoogleTests (Windows release, Linux amd64 release in the container, arm64 under QEMU). `devTools/datasets/test_imu_models.py`: 11 pytest tests. Both run in `devTools/testing/linux/run.sh` (`cpp` and `python` suites).

## Open decisions

1. **Bundle adjustment:** GTSAM decided and integrated; it matches Stereo_VO on KITTI 00 (0.98 %). Built for windowsx86-64 so far; linuxx86-64 and linuxarm64 builds (in the test containers, and for the Orange Pi image) are next. vio-core builds without it where no GTSAM build exists, and the BA tests skip. Open: whether BA should be on for FRC; on EuRoC MH_01 it hurts at KITTI settings (above).
2. **Noise numbers:** decided: SystemCore stays simulated until real measurements exist; its preset's fields get replaced in place with `kind: measured` provenance once Allan variance data from real units comes in. The ADIS16448 figures are now verified against EuRoC's `sensor.yaml`. The other chip-datasheet densities still need checking against the PDFs.
3. **Step 3 datasets:** downloaded to `F:\vio-data` (74 GB on disk with the unpacked copies): all 11 EuRoC sequences (11.7 GB of ASL zips, 30 GB on disk) and KITTI odometry grayscale with calibration and poses (23.17 GB zip, 44 GB on disk; CC BY-NC-SA 3.0, benchmarks only). The zips in `download/` (35 GB) can be deleted once unpacked, but a rerun of fetch_datasets.py would then download them again.
4. **Step 9 (RK3588S optimization)** is deferred until there's a baseline and a profile.

## Starting while moving

Added 2026-12-28. VIO finds "down" from the accelerometer over its first 0.2 s, which is wrong by the robot's own acceleration if it is moving then: by up to 16° in the recordings below. It used to trust that to about 0.6° and then blamed the accelerometer for the rest.

Now, if the first images (within 150 ms) show motion, it starts over with "down":

- **On a robot:** as the level calibration found it ([below](#level-calibration)), or without one as the left camera is mounted, to 0.1 rad; until 2026-12-29 it was 0.05, which the table uses. (`--robot` or `--level-up` in `vioReplay`.)
- **Otherwise:** as the accelerometer says, but only to 0.2 rad. The images then correct it.

If the first images show no motion, nothing changes.

| RMS position error, cm (median / mean / worst) | Before | Now | Now, on a robot |
|---|---:|---:|---:|
| 34 simulated clips of 8 s, used to choose the settings | 6.0 / 11.3 / 62.5 | 6.6 / 13.0 / 106.8 | **5.3 / 10.5 / 57.9** |
| 42 others | 9.7 / 15.0 / 70.8 | 8.9 / 14.9 / 90.3 | **8.9 / 12.0 / 55.5** |
| 16 recordings on a person's head ([QUESTNAV.md](../devTools/bench/QUESTNAV.md)) | 8.5 / 12.0 / 49.0 | 7.1 / 8.2 / 21.7 | does not apply |

- **On a robot the error is 11% smaller** per clip (geometric mean) in both simulated groups. Starting at the true pose and speed would give 12%, so little is left to gain. Not every clip improves: 44% and 60% did, 29% and 26% got worse.
- **Without the mounting there is no clear gain** in simulation (4% worse and 4% better), but there is on the head recordings, whose starts are further off level.
- **Starts at rest:** the results of all 127 simulated drives that start at rest are identical to the last byte, with and without `--robot`. Not yet checked on real recordings.

On `main`, where late tags make the filter go back and run frames again, the start in motion is part of what is run again. What it is worth there is [below](#slopes-and-a-bug-they-showed), together with a fix that was worth more.

## Level calibration

Added 2026-12-29. "Down" can be learned before a match and kept in the settings, so that a start in motion doesn't have to find it (`LevelCalibration.h`, "Level Calibration" on the VIO page).

What knowing it is worth, on 124 real clips of 10 s (EuRoC, TUM-VI, PennCOSYVIO; measured on the `that-otter-nav` build, change off to on). These figures are from before the fix [below](#slopes-and-a-bug-they-showed), which brings "Nothing" to 8.2 cm on `main`, so knowing "down" gains less than this table says:

| Known at the start | Median error after 10 s, cm | Per clip |
|---|---:|---:|
| Nothing | 14.0 to 9.6 | 37% less |
| "Down", exactly | 6.8 to 7.3 | 5% more |
| "Down", 2° off, trusted to 0.6° | 8.0 | |
| "Down", 2° off, trusted to 0.05 rad (3°) | 7.2 | 13% less than the row above |

"Down" came from the ground truth there, because in these recordings nothing drives on a floor. A calibration carried from one run to the next is only tested in simulation (`LiveVioTest.LearnsWhichWayIsUp`), not on a robot.

How it is learned, from the filter's own attitude:

- **Standing still for 3 s**, or **driving for 20 s**, whose mean it takes. Standing still wins, as the accelerometer then shows only gravity.
- **Refused** if the robot tilts by more than 3° RMS over the 20 s, as when it is carried, or while the filter knows its tilt to worse than 0.02 rad. The 3 s, 20 s and 3° are judgement, not tuned.
- **Forgotten** when the IMU changes, or is found to sit over 2° differently.

How far off it was against the ground truth, in the first 60 s of 37 real recordings:

| | Windows | Median | 90% within | Worst |
|---|---:|---:|---:|---:|
| Standing still, 3 s | 12, in 5 EuRoC flights | 0.3° | 0.8° | 1.0° |
| Moving, 20 s, carried or flown | 53, in 32 recordings | 0.6° | 2.2° | 3.2° |

So the 0.1 rad (6°) that a start in motion allows covers it. The second row only checks the measurement of "up": most of these recordings would be refused for tilting. A slope is only noticed by comparing: with the camera's angles on the robot, or, if those are not set, with the IMU's nearest axis. The page warns above 5°.

## Slopes, and a bug they showed

Added 2026-12-29. The bumps of the 2026 field slope by 14.6°, and a robot that starts there in motion is not level. Checked on 15 of the simulated 2026 runs of [FRC-VIO-sim](https://huggingface.co/datasets/jnemecek/FRC-VIO-sim) (4 hard-bump matches, 11 autos): clips of 3 to 5 s that start in motion, 66 of them on a bump and 88 on the flat, from 14 runs. Images 640 wide, calibration errors as in the library benchmark, IMU noise x10. First without the two settings [below](#refining-the-stereo-calibration-while-driving):

| Median position error after 3 s, cm | Bump, before | Bump, now | Flat, before | Flat, now |
|---|---:|---:|---:|---:|
| "Down" from the accelerometer, to 0.2 rad | 20.6 | 18.5 | 28.4 | 22.4 |
| Level, to 0.05 rad (level calibration) | 15.8 | 15.5 | 19.4 | 19.4 |
| The true "down", to 0.05 rad | 27.0 | **14.5** | 19.4 | 19.4 |

- **The bug:** the true "down" gave the worst result. `InitializeFromGravity` took the tilt's uncertainty along the IMU's x and y axes. If the IMU is not level, part of that is yaw, which then turned by up to 10°, and one direction of the tilt was taken as known. `SetUp` did the same to a lesser degree. It is now taken across "up" (`EskfTest.AnUncertainTiltLeavesTheYawAlone`). An IMU mounted askew or on its side had this everywhere, not only on slopes: EuRoC's and others' do.
- **On the 124 real clips** the fix alone brings the median error from 15.2 to 8.4 cm (43% less per clip, 95% range 34 to 51%). The start in motion adds 10% to that (5 to 15%), 8.2 cm. Without the fix it seemed to be worth 43%: it was mostly making up for the bug.
- **Whole recordings** hardly change: ATE 2% less on EuRoC's 11, the same on TUM-VI's 6 (geometric means), none more than 8% worse. The published benchmarks stand.
- **Level is wrong on a bump, but does little harm.** After 1 s the error is 41% larger than with the true "down"; after 3 s, 5% (-5 to +19%). The images and the IMU have found the slope by then: the tilt error is 10.7° after 0.2 s, 3.9° after 1 s, 1.5° after 3 s.
- **Trusting level less, 0.1 rad instead of 0.05**, is now the default. Without the two settings below it is a trade: 9% better on a bump after 1 s, 5% worse on the flat, the same later. With them, as on a robot, the accelerometer counts for less, slopes are found later, and 0.05 made a start on a bump worse than no level calibration at all:

| Median position error, cm, with both settings below | Bump, 1 s | Bump, 3 s | Flat, 1 s | Flat, 3 s |
|---|---:|---:|---:|---:|
| No level calibration | 13.7 | 14.9 | 8.2 | 15.2 |
| Level, to 0.05 rad | 17.2 | 13.4 | 3.2 | 11.2 |
| Level, to 0.1 rad | **11.7** | **10.9** | 3.6 | 11.5 |
| The true "down", to 0.05 rad | 6.7 | 9.1 | | |

- **With tags** level did do harm: a tag in the first image had shown the slope, and level then replaced it. Now a tag that came first keeps its say (`EstimatorTest.ATagKnowsTheSlopeBetterThanTheLevel`):

| With tags, median per clip, cm | RMS | Largest error |
|---|---:|---:|
| Bump, before | 19.3 | 80 |
| Bump, now | **13.6** | **39** |
| Bump, without a level calibration | 12.0 | 35 |
| Flat, before | 8.2 | 21 |
| Flat, now | 8.2 | 21 |

That is at 0.05 rad and without the settings below. With them, on a bump: 12.0 cm RMS at 0.05 rad, 10.9 at 0.1, 9.5 without a level calibration (0.1 against none: 6% more, -6 to +23%).

- **Learning over bumps** is safe: from the ground truth of all the 2026 runs, stretches of 10 s that are not refused for tilting were at most 0.5° off. Learning while *standing* on a bump is not: it saves 14.6°. Hence the warning.
- **Starting at rest on a bump** needs none of this: the accelerometer is used then, and right.

## Pigeon and navX3 at 400 Hz

Since 2026-12-28 the Pigeon 2, Pigeon 3 and navX3 presets send at 400 Hz, for SystemCore's CAN FD buses. That is an assumption: CTRE publishes no highest rate that we found, and Studica [limits the navX3 to 200 Hz on SystemCore for now](https://learn.studica.com/docs/frc/navx3/code). Results made with these presets before that used 100 Hz for the Pigeons, and are not redone.

What the rate changes, on six simulated drives with two calibration errors each (12 runs per row, IMU noise x10):

| Device | Rate | Median error | Against the lower rate | Better / worse |
|---|---|---:|---:|---:|
| Pigeon 2 | 100 to 400 Hz | 3.9 to 3.9 cm | x0.98 | 5 / 5 |
| Pigeon 3 | 100 to 400 Hz | 4.8 to 3.9 cm | x0.77 | 9 / 1 |
| navX3 | 200 to 400 Hz | 4.4 to 4.0 cm | x0.96 | 6 / 5 |

The Pigeon 2 and 3 differ mostly in constants that should matter little here, and each has one draw of random errors per drive. So read the three rows together: a higher rate does no harm and may help a little.

## Tight fusion beside VIO

**Tight Camera and IMU Fusion** (`tight`, off by default) solves the last views and IMU readings together every 80 ms on a third background thread, and corrects the filter with the motion. It rests while tags are seen and starts once none has been seen for 0.5 s. On 94 simulated drives it gives 0.87 of the error without AprilTags, and no change with them: [ABLATION.md](../devTools/bench/ABLATION.md#tight-fusion-at-a-slower-pace-in-the-background). Not timed on an Orange Pi 5.

## Refining the stereo calibration while driving

Since 2026-12-29 the live path has two more settings, both on by default:

- **Refine Stereo Calibration** learns what little the stereo calibration is off by (`DisparityCalibrator`), and PhotonVision saves it for the next start, in pixels of the cameras' own size, so that it still holds when the tracking size changes. A drive teaches it; standing still does not. A new stereo calibration, or turning it off, forgets it. Beyond 2 px the VIO page asks for a new stereo calibration.
- **Accelerometer Noise** (10) multiplies the accelerometer's noise on top of the IMU's Noise Scale (10).

Together they give 0.52 of the earlier error on 94 simulated drives, 0.70 with AprilTags, and no clear change on real recordings with good calibrations: [ABLATION.md](../devTools/bench/ABLATION.md#calibration-accelerometer-noise-and-tight-fusion-2026-12-29). A whole server was tested with a EuRoC recording as its cameras and its power cut: it started again from what it had learned. No robot has driven with it yet.
