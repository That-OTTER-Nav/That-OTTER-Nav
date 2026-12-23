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
.venv\Scripts\python -m pytest                 # 123 tests; the Blender and Isaac tests skip when those are not installed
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
| Fields 2022–2026 + pre-tag | `fields.py`, `fieldcad.py` | Tag layouts from WPILib (`AprilTagFields`), checked tag by tag against FIRST's field drawings (`tests/first_tag_tables.py`); families and sizes from FIRST: 2023 16h5 6 in, 2024–2026 36h11 6.5 in. FIRST's 2022 field had no AprilTags, so 2022 loads as a tagless field with its real dimensions. Procedural field: carpet, tape, perimeter, a panel and post behind each tag, clutter. FIRST's official field CAD (`field.cad: true`, Isaac) is downloaded, converted and aligned locally; see *FIRST field CAD* below |
| Robot | `motion.py`, `scenario.py` | Swerve (heading keyframes, fixed or tangent) or tank (tangent only; turn-in-place not modeled); stereo rig height, tilt, yaw, baseline; IMU offset and mounting yaw |
| Cameras | `camera.py`, `optics.py`, `camera_presets.yaml`, `postprocess.py` | Sensor presets (OV9281, OV2311 mono; OV9782, AR0234 color; OV5647 rolling) and lens presets (50° rectilinear to 120° f-theta), or set by hand: resolution, exposure (motion blur), full-well/read noise, ADC depth, gamma, rolling-shutter toggle (Blender/Cycles) as a negative control. See *Cameras* below |
| Conditions | `manifest.py`, `postprocess.py` | Lighting presets `arena`, `stage`, `glare`, `dim`, `dark`; 120 Hz flicker integrated over each exposure (per row with a rolling shutter); crowd density; clutter |
| Disturbances | `disturbances.py`, `odometry.py` | Speed-locked vibration spectra per drivetrain (swerve 4–22 Hz band fitted to robot logs); impacts (smooth high-g spike + recovery + angular kicks; scripted or Poisson); wheel slip in `odometry0`; other robots as moving occluders; partial lens obstruction; mid-match faults (`camfaults.py`): dust landing on a lens, camera dropouts (monocular gaps), both listed in `photonvision.json` |
| IMU devices | `imu_presets.yaml` | ideal, Pigeon 2, Pigeon 1, navX-MXP, navX2-MXP, Canandgyro, ADIS16470, ADXRS450 (heading only). Pigeon 2, navX-MXP and ADIS16470 carry values measured from public FRC robot logs (sources listed per preset; see `devTools/datasets` README, *FRC robot logs*); the others are placeholders until Phase 3's device models land |
| Scenario library | `scenarios/` | 11 scenarios covering every field year, two replaying real match traces; see [scenarios/README.md](scenarios/README.md) |
| Modify datasets | `augment.py`, `realtags.py` | IMU vibration/shocks from ground-truth speed, photometric changes, AprilTag insertion from ground truth (validated with the stock detector). For real stereo datasets, `--layout auto` places tags on real surfaces and `--occlusion` hides them behind real objects; see *Tags in real datasets* |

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

## Cameras

`robot.cameras.sensor` and `robot.cameras.lens` pick presets from `frcsim/camera_presets.yaml`;
keys set in the scenario override them.

- **Lenses** are defined by their projection (rectilinear, equidistant/f-theta, equisolid,
  stereographic, or a blend with rectilinear) and their horizontal field of view. The dataset's
  `sensor.yaml` carries the OpenCV model fitted to that projection: 5 coefficients when they fit
  to 0.02 px, else the 8-coefficient rational model (`distortion_rational: [k4, k5, k6]`),
  which PhotonVision's OPENCV8 calibration also uses. The 5-term model is 6 px off for a 100° f-theta lens
  and non-monotonic at 120°; the rational fit is within 0.02 px for every preset. Lenses also
  set vignetting (cos^p of the ray angle), a Gaussian blur growing from center to corner, and
  lateral chromatic aberration (color sensors).
- **Resampling.** Renderers draw an undistorted image; post-processing remaps it through the lens
  with Lanczos, pre-blurring where a wide lens compresses the render so the corners don't alias.
  (Bilinear resampling softened edges enough to raise the corner error from 0.32 to 0.40 px.)
- **Mono sensors** record luminance. **Color sensors** see camera RGB (scene sRGB through a
  crosstalk matrix, times each channel's sensitivity). They sample it through their Bayer filter,
  add shot and read noise per photosite and quantize at their ADC depth. The result is
  demosaiced (OpenCV edge-aware), white balanced and color corrected, and written as BGR. Bayer
  order, noise and sensitivities are nominal values, not datasheet figures.
- **Gamma and blur.** Lens blur happens in linear light and the sensor's gamma curve comes after,
  so an edge's 50% crossing moves toward the dark side: a blurred tag's detected corners land
  inward, by about the blur size. With gamma 2.2 the mean corner error grows from 0.26 px
  (no blur) to 0.68 (sigma 0.6) and 0.97 (0.9). With a linear output it stays at 0.13–0.15.
  Real cameras whose ISP applies gamma should show the same effect. `frcsim validate` therefore
  detects on images linearized with the sensor's gamma (recorded in `photonvision.json`), which
  measures geometry; `--as-recorded` detects on the images as written.
- **Check** (`tests/test_optics.py`, OpenCV renderer, linearized). Mean corner error is
  0.12–0.20 px for OV9281/OV9782/OV2311/AR0234 with 50°, 70°, 100° and 120° lenses, with no
  decodable view missed.

## Tags in real datasets

`frcsim augment tags SRC DST --layout auto --occlusion` works on any stereo dataset with
calibration and ground truth (plan item 4.4).

- **Placement** (`realtags.place_tags`). Stereo depth (SGBM on the rectified pair) on sampled
  frames gives candidate patches that are planar to within 1 cm over a tag's footprint, near
  vertical, and facing the camera. A candidate is kept when the other views that should see it
  agree with its depth; moving objects, glass and reflections fail that. Its plane is then refit
  over three times the tag's footprint in each agreeing view and averaged.
- **Check** (simulated field, true surfaces known). Tag centers land 0.4–2.0 mm from the real
  wall. Normals are 0.5–3.8° off, one tag 8.4°.
- **Occlusion** (`realtags.OcclusionMasker`). Per frame, stereo depth more than 5 cm + 3% in
  front of the tag's plane hides it there. A stereo hole takes the majority of the valid pixels
  around it. The disparity search covers objects down to 0.4 m. Against the true geometry of a
  robot crossing in front of the tags: 49 of 84 mostly hidden views caught, 5 of ~740 clear views
  wrongly hidden by over 20%, mean error 0.05 of a tag's area. The misses are where the robot
  sits in the image band only one camera sees, where stereo can't tell a near object from
  unmatched background; there tags stay drawn.
- **One surface per tag.** The whole footprint must lie on the surface at its center (95% of
  stereo points within the plane's noise); a tag hanging over a board's edge onto the wall a few cm
  behind it is rejected. The plane fit starts from the window's center and trims by median
  absolute deviation, which such a step can't inflate.
- **Real data.** EuRoC V1_01_easy: see `devTools/datasets/README.md`.
- **Light.** Tags are drawn in linear light using the dataset's gamma (`photonvision.json`
  `cameras.gamma`; real datasets without it are taken as linear, as EuRoC's MT9V034 is).

## FIRST field CAD (Isaac only)

`field: {cad: true}` renders FIRST's official field model instead of the procedural one. FIRST's
CAD can't be committed, so it is downloaded and converted locally into `FRCSIM_FIELD_CAD`
(default `devTools/datasets/data/field_cad`, git-ignored). A scenario converts and aligns its
season on first use; to do it ahead of time:

```powershell
.venv\Scripts\python -m frcsim field convert 2023 2024 2025 2026   # fetch STEP, convert to USD (~3-6 min each)
.venv\Scripts\python -m frcsim field align 2025 --variant welded
.venv\Scripts\python -m frcsim field status
```

- **Conversion.** NVIDIA's CAD converter in Isaac Sim (`render/isaac_cad.py`) turns the STEP
  into USD, keeping the CAD's appearance colors. It then lists the tag parts (FE-00083 in 2024–2026,
  FE-00081 in 2023, GE24224 on the 2024 stage), the carpet sheets, and each body's FIRST part number.
- **Alignment.** The CAD's own frame (inches, Y up, origin at field center) is fitted to the
  WPILib field frame from its tag faces (the vinyl sheets): a label-free rigid fit, with the CAD's
  tag labels used only to break the tie of a point-symmetric field. Residuals: 2023 0.3 mm,
  2024 1.6 mm rms (4.3 max), 2025 1.0 mm (2.8 max), 2026 0.1 mm. Labels aren't trusted: the 2025 CAD
  labels the red processor tag 16 instead of 3. FIRST publishes one CAD per season. In 2025
  and 2026 it matches the welded field; the AndyMark layouts differ from it by up to 70 mm
  (2025) and 20 mm (2026), so `cad: true` with `variant: andymark` is refused.
- **Rendering.** The aligned CAD is referenced into the Isaac stage. Its tag parts and carpet
  are hidden: the manifest still draws each tag and a 10.5 in backing panel exactly at the official
  pose, plus the textured carpet. The CAD supplies the walls, field elements and tape, so the
  procedural walls, clutter and tape lines are dropped. Materials: see *Field appearance*.
- **Check.** Close-range renders validate on every CAD season: mean corner error 0.35 px (2023),
  0.19 (2024), 0.19 (2025), 0.16 (2026), with no decodable view missed (`tests/test_fieldcad.py`).
  Under the `arena` preset the 2023 driver-station wall clips to white at the reference exposure.

## Field appearance

Colors and textures are calibrated on FIRST's field photo albums (2023–2026, linked from FIRST's
playing field and archived games pages). The albums were downloaded, measured and deleted; the
numbers live in `frcsim/carpet.py` and `frcsim/appearance.py`, with how each was measured.

- **References in the photos.** Each AprilTag detected in an album gives a white (paper, 0.8) and
  a black (ink, 0.04) in the same light as the panel around it. The tag's black/white ratio also
  gives the camera's contrast curve: a power of 1.1–1.5 on linear light (JPEG and phone tone
  mapping), which is taken out. White tape does the same for the carpet.
- **Carpet.** Mean albedo 0.08. Its texture matches the photos' contrast at every scale from 1 mm
  to 32 mm (std/mean of block averages: 0.41 at 1 mm, 0.18 at 4 mm, 0.09 at 16 mm). The old
  procedural carpet had nothing finer than ~2 cm and too much contrast at 1–3 cm. One 4.1 m tile
  at 1 mm/px (`carpet.py`), written per render with the raw frames and repeated; both Isaac and
  Blender use it.
- **Materials from FIRST's drawings.** FIRST's CAD colors are display colors: alliance red at
  0.8 albedo, aluminum as matte near-white. Every season's drawing package gives each FIRST part's
  material, and for HDPE its color (black, white, natural, red, blue). 2026's drawings are scans;
  their OCR text is parsed too. The packages are downloaded, read and deleted (2026's is 300 MB);
  `source/drawing_cells.json` keeps the text. Drawings cover 14–29% of CAD bodies (1070 in 2025,
  1584 in 2026); fasteners and bought parts keep the CAD's color, mapped to a material when it is a
  known SolidWorks appearance (`CAD_COLOR_CLASSES`).
- **Albedos.** Black HDPE 0.06 (reef base 2025, tower 2026), natural HDPE 0.55 (2026 trench),
  white panels 0.75 (2023), alliance red ~(0.2, 0.05, 0.03) and blue ~(0.03, 0.1, 0.25) linear RGB
  (within ~50%). Metals and polycarbonate keep physically based values. 2024's tags sit behind
  polycarbonate, whose glare spoils the reference; 2024 readings aren't used.
- **Instances.** RTX takes an instanced part's material from its prototype and ignores bindings
  above it, so bodies that get a drawing material are de-instanced (1004 instances in 2025). The
  2025 reef base went from albedo ~0.20 to ~0.08 in the render.

## Pre-rendered library

The benchmark library is pre-rendered and frozen: 11 scenarios x 20 variations, rendered once and
kept on D:, so every evaluation sees the same frames. Each variation is reproducible from its seed
and overrides (`sim/variation.json`), but the saved copy is the reference.

```
# 1. Pool of real match windows and per-period motion limits, from the licensed FRC logs only
cd ..\datasets && ..\sim\.venv\Scripts\python -m vioconv tracepool --out D:/frc-sim-library/traces --lengths 7 9 11 15 17 32
# 2. Render (resumable; a finished dataset is skipped)
cd ..\sim && .venv\Scripts\python -m frcsim library --variations 20 --pool D:/frc-sim-library/traces/index.json --out D:/frc-sim-library/v1 --video
# 3. Restore EuRoC PNG frames for a tool that needs them
.venv\Scripts\python -m frcsim unpack D:/frc-sim-library/v1/spike_2024/v00
```

A scenario fixes what its datasets are about (field year and variant, drivetrain, camera sensor
and lens, lighting preset, scripted faults, path shape). Everything else is drawn per variation
from real-world data, never from what makes detection or VIO succeed (`frcsim/variations.py`):

| Axis | Drawn from | Source |
|---|---|---|
| Ego motion, trace scenarios | a different real match window per variation where the robot drives (+ random red/blue mirror) | measured |
| Ego motion, path scenarios | speed and acceleration limits = 95th percentiles of one real match period; waypoints jittered 0.25 m | measured; jitter assumed |
| Other robots | 5 (six per match, three per alliance), each replaying a window from a different real match log, parked robots included at their real frequency, mirrored onto its alliance's half | measured |
| Collisions | 0.07 Hz, velocity change 0.5–2.0 m/s (events > 2 g in-band in two teams' accelerometer logs); spike 3–12 g | measured; spike assumed |
| Vibration level | log-normal robot-to-robot spread, sigma 0.2 around the fitted preset | measured |
| IMU device | in proportion to each device's Java import count on GitHub (navX 51%, Pigeon 2 24%, ADXRS450 10%, Pigeon 1 8%, ADIS 5%, Canandgyro 1%) | measured |
| Camera mount | height +-0.10 m, tilt +-8 deg around the scenario's | assumed |
| Lighting | brightness log-normal sigma 0.2, crowd density 0.3–1.0 | assumed |

A draw is redrawn only when it is physically impossible: a robot leaving the field, driving
through a tag-bearing structure that is solid in the CAD scene or through another robot (centers
closer than 0.75 m), or a tank path needing a turn in place. No variation is dropped because of what the cameras would see. ADXRS450 robots have a
heading but no 6-axis IMU (`imu0/heading.csv` only), as on real robots.

Frames are stored as one lossless FFV1 video per camera (`mav0/camN/data.mkv`), checked frame by
frame against the PNGs before these are deleted; `data.csv` still lists every frame by timestamp.
FFV1 is 12% smaller than PNG on the spike render (H.264 lossless 19%, at half the encode speed).
One pass of the library is ~7.7k stereo frames; 20 variations are ~130 GB and ~35+ hours of
Isaac time. The rolling-shutter control renders in Blender (Isaac has no rolling shutter).
`library_log.jsonl` records each dataset's outcome and time.

## Layout

```
frcsim/            package: scenario, motion, disturbances, trajectory, imu (+ imu_presets.yaml),
                   odometry, camera (+ camera_presets.yaml), optics, fields, fieldcad, carpet,
                   appearance, manifest, postprocess, camfaults, export, validate, augment,
                   realtags, variations, videostore, cli
frcsim/render/     blender_scene.py (runs in Blender), isaac_scene.py and isaac_cad.py (run in Isaac Sim),
                   opencv_backend.py, *_backend.py launchers
scenarios/         scenario library (+ traces/: real match traces from licensed FRC logs, with licenses/)
tests/             pytest
docs/              images for this README
```
