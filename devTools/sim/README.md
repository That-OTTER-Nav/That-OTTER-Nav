# devTools/sim (development only)

Simulation that **generates and modifies test and training datasets** for photonvision-vio
(PLAN.md, Phase 5). It is not part of the Gradle build and is never packaged in a release. Output
is a dataset in the [devTools/datasets/FORMAT.md](../datasets/FORMAT.md) layout, written to
`devTools/datasets/data/sim/` (git-ignored).

![Blender render of the spike scenario: left and right cameras facing the 2024 blue speaker tags](docs/spike_2024_stereo.png)

## Machine and versions (spike, 2026-12-22)

| | |
|---|---|
| GPU | NVIDIA GeForce RTX 5070 Ti, 16 GB |
| Driver | 610.88 (CUDA 13.3) |
| OS | Windows 11 Home 10.0.26300 |
| Blender | 5.1.0, Cycles on OptiX (`C:\Program Files\Blender Foundation\Blender 5.1`) |
| Isaac Sim | 6.3.0.0, pip install in `D:\isaac-sim\.venv` (Python 3.12), RTX real-time path tracing |
| frcsim Python | 3.13 venv in `devTools/sim/.venv`; robotpy-apriltag 2026.2.1 (WPILib's detector and field layouts), OpenCV 5.1, NumPy, SciPy |

## Quick start

```powershell
cd devTools/sim
uv venv --python 3.13 .venv
uv pip install --python .venv -e ".[test]"
.venv\Scripts\python -m pytest                 # 71 tests; the Blender and Isaac tests skip when those are not installed
.venv\Scripts\python -m frcsim info            # fields, IMU presets, renderers found
.venv\Scripts\python -m frcsim generate scenarios/spike_2024.yaml --validate
.venv\Scripts\python -m frcsim library         # every scenario in scenarios/
```

`generate` options: `--seed N` (overrides the scenario's), `--backend blender|isaac|opencv|none`,
`--frames N` (first N frames only), `--samples N`, `--out DIR`, `--validate`. `validate DATASET`
works on any FORMAT.md dataset with `field.json` and ground truth. `augment {imu,photometric,tags}
SRC DST` modifies an existing dataset (plan item 5.8).

## How it fits together

```
scenario.yaml + seed ──> scenario.build ──> Trajectory (planar path/trace + vibration + impacts)
                                          ├─> imu.synthesize (per-device preset) ─┐
                                          ├─> odometry.synthesize (wheel slip)    ├─> export: mav0/imu0, state_groundtruth_estimate0,
                                          ├─> ground truth at 200 Hz              ┘           odometry0, cam*/sensor.yaml
                                          └─> manifest.build (scene, lights, per-frame camera and robot poses)
                                                   └─> renderer: blender | isaac | opencv  (linear images, padded camera)
                                                          └─> postprocess (distortion, flicker, exposure, obstruction,
                                                                           shot + read noise, gamma) ─> mav0/cam*/data/*.png
```

- **Reproducible by seed.** Every random choice draws from a named stream seeded by
  `(seed, crc32(name))`, so changing one part of a scenario doesn't reshuffle the rest. Same seed,
  same machine: byte-identical dataset (tested with the CPU renderer). GPU renders can differ in
  the last bits across GPUs or drivers; IMU, ground truth and odometry are exact everywhere.
- **The manifest is the renderer interface.** All randomness (props, crowd, lights) is resolved
  in the venv, so Blender, Isaac Sim and the CPU tag renderer draw the same scene.
- **IMU consistent with ground truth.** Motion has analytic first and second derivatives, so an
  ideal IMU integrates back to the ground-truth pose (strapdown test: < 1 mm after 5 s, lever arm,
  mounting yaw and an impact included).

## What the scenarios control (plan items 5.2–5.7)

| Item | Where | Notes |
|---|---|---|
| Fields 2022–2026 + pre-tag | `fields.py` | Tag layouts from WPILib (`AprilTagFields`), checked tag by tag against FIRST's field drawings (`tests/first_tag_tables.py`); families and sizes from FIRST: 2023 16h5 6 in, 2024–2026 36h11 6.5 in. FIRST's 2022 field had no AprilTags, so 2022 loads as a tagless field with its real dimensions. Procedural field: carpet, tape, perimeter, a panel and post behind each tag, clutter. Official field CAD can't be committed; `field.mesh:` imports a local glTF/OBJ/STL/FBX instead |
| Robot | `motion.py`, `scenario.py` | Swerve (heading keyframes, fixed or tangent) or tank (tangent only; turn-in-place not modeled); stereo rig height, tilt, yaw, baseline; IMU offset and mounting yaw |
| Cameras | `camera.py`, `postprocess.py` | Resolution, HFOV, radial-tangential distortion, exposure (motion blur), full-well/read noise, gamma, gray or color, rolling-shutter toggle (Blender/Cycles) as a negative control |
| Conditions | `manifest.py`, `postprocess.py` | Lighting presets `arena`, `stage`, `glare`, `dim`, `dark`; 120 Hz flicker integrated over each exposure (per row with a rolling shutter); crowd density; clutter |
| Disturbances | `disturbances.py`, `odometry.py` | Speed-locked vibration spectra per drivetrain; impacts (smooth high-g spike + recovery + angular kicks; scripted or Poisson); wheel slip in `odometry0`; other robots as moving occluders; partial lens obstruction |
| IMU devices | `imu_presets.yaml` | ideal, Pigeon 2, Pigeon 1, navX-MXP, navX2-MXP, Canandgyro, ADIS16470, ADXRS450 (heading only). **Placeholder noise values** until Phase 3's device models land |
| Scenario library | `scenarios/` | 10 scenarios covering every field year; see [scenarios/README.md](scenarios/README.md) |
| Modify datasets | `augment.py` | IMU vibration/shocks from ground-truth speed, photometric changes, AprilTag insertion from ground truth (validated with the stock detector) |

## Validation (spike step 5)

`frcsim validate` detects tags with WPILib's AprilTag detector (the native library PhotonVision's
AprilTag pipeline uses) and compares every corner with its projection from the ground-truth pose,
`field.json` and `sensor.yaml`.

Spike result (`spike_2024`, seed 1234, Blender Cycles/OptiX, 681 stereo frames, every 2nd frame
checked): **394 tag views detected, 1 decodable view missed per camera, corner error 0.35 px mean,
0.55 px p95, 0.68 px max; systematic offset 0.01 px.** It's the same through the exact per-frame
camera poses and through interpolating the 200 Hz ground truth with `T_BS`. Render time: 1.0 s per
stereo frame (11.4 min for the clip).

The same spike through Isaac Sim (RTX real-time path tracing, same manifest): **393 tag views
detected, 1 and 2 decodable views missed, corner error 0.31 px mean, 0.51 px p95, 0.63 px max;
systematic offset -0.02 px; no spurious detections.** Render time: 0.81 s per stereo frame
(9.2 min), after a one-time ~90 s shader compile on first launch.

![Blender vs Isaac Sim, spike_2024 cam0 at t = 2.5 s and 8.5 s](docs/spike_2024_blender_vs_isaac.png)

Findings that matter outside the simulator:

1. **Half-pixel corner convention.** The AprilTag library reports corners with pixel centers at
   +0.5 (the image's top-left corner is (0, 0)); OpenCV calibration and projection put the first
   pixel's center at (0, 0). Before correcting for this, every corner was off by (+0.51, +0.50) px.
   Upstream PhotonVision passes detector corners to `solvePnP` unchanged, so it carries this bias
   against its OpenCV-convention calibrations. This fork fixes it at the source:
   `AprilTagDetectionPipe` shifts corners, center and homography by -0.5 px, so solvePnP, the
   homography estimator, multi-tag and the corners sent to clients all use OpenCV's convention
   (`AprilTagDetectionPipeTest`; regenerated goldens moved every corner by exactly -0.5 px and
   poses by at most 3.8 mm). The Python validator calls the raw library, so it still compares in
   the detector's convention (`validate.DETECTOR_PIXEL_OFFSET`).
2. **Decodable size.** 36h11 decodes reliably from ~4.5 px per cell (36 px black edge), so the
   validator counts smaller tags as visible but not expected.
3. **Blur moves corners.** Gaussian blur of sigma 0.3 / 0.6 / 1.0 px gives 0.32 / 0.69 / 1.07 px
   mean corner error, symmetric around the tag. That biases range more than bearing.
4. **Lens distortion** adds unbiased corner error (the detector fits straight edges): 0.48 px mean
   at k1 = -0.12, versus 0.29 px undistorted with the CPU renderer.
5. OpenCV's AprilTag dictionaries generate markers rotated 180° from the orientation the detector
   and PhotonVision's `TargetModel` expect; `fields.tag_image` rotates them back.

## Platform decision (plan item 5.1)

**Isaac Sim primary, Blender fallback.** Both backends render the same renderer-neutral manifest
and share the post-processing, so a dataset differs between them only in the light transport.

| | Isaac Sim 6.3 (RTX) | Blender 5.1 (Cycles/OptiX) |
|---|---|---|
| Spike corner error (mean / p95) | 0.31 / 0.51 px | 0.35 / 0.55 px |
| Render time, 681 stereo frames | 9.2 min | 11.4 min |
| Motion blur | yes (averages the exposure's sub-sample poses) | yes (Cycles motion blur) |
| Rolling shutter | no: `--backend isaac` refuses rolling-shutter scenarios | yes |
| Hardware | NVIDIA RTX only, ~28 GB install | any GPU or CPU, ~0.5 GB |

- Use **Isaac Sim** for global-shutter scenarios on RTX machines: faster, slightly lower corner
  error, and the path to physics-driven robots later.
- Use **Blender** for rolling-shutter scenarios (`rolling_shutter_2024_negative_control`) and on
  machines without an NVIDIA RTX GPU.
- The CPU tag renderer (`--backend opencv`) draws only tags over a flat background. It's for
  tests, CI and tag insertion, not a fallback scene renderer.

Isaac surfaces match Blender's: Blender's procedural noise shaders are baked into tileable
textures with the same spatial scales and ramps, the carpet has the same two-scale noise and tape
lines, and the world background is a dome light. Light intensities were calibrated against
Blender on the same frames (`LIGHT_SCALE = 230`, linear mean within 1%); the carpet still renders
~40% darker in Isaac and the walls ~20% brighter, so the two backends differ slightly in how
light falls on surfaces at different angles.

## Isaac Sim

Installed with (pip packages from pypi.nvidia.com, cache on D: to spare C:):

```powershell
cd D:\isaac-sim
$env:UV_CACHE_DIR = "D:\isaac-sim\.uv-cache"
uv venv --python 3.12 .venv
uv pip install --python .venv "isaacsim[all,extscache]==6.3.0.0" --extra-index-url https://pypi.nvidia.com --index-strategy unsafe-best-match --prerelease=allow
```

Before the first use, accept NVIDIA's Omniverse EULA once by running `D:\isaac-sim\.venv\Scripts\isaacsim.exe`
and answering the prompt. Then `frcsim generate ... --backend isaac` renders through it
(`FRCSIM_ISAAC_PYTHON` points elsewhere if needed). The download cache `D:\isaac-sim\.uv-cache`
is only needed to reinstall.

## Layout

```
frcsim/            package: scenario, motion, disturbances, trajectory, imu (+ imu_presets.yaml),
                   odometry, camera, fields, manifest, postprocess, export, validate, augment, cli
frcsim/render/     blender_scene.py (runs in Blender), isaac_scene.py (runs in Isaac Sim),
                   opencv_backend.py, *_backend.py launchers
scenarios/         scenario library (+ traces/ for replayed teleop logs)
tests/             pytest
docs/              images for this README
```
