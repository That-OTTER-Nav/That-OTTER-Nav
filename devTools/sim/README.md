# devTools/sim (development only)

Simulation that **generates and modifies test and training datasets** for photonvision-vio
It is not part of the Gradle build and is never packaged in a release. Output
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
| Cameras | `camera.py`, `optics.py`, `camera_presets.yaml`, `postprocess.py` | Sensor presets (OV9281, OV2311 mono; OV9782, AR0234 color; OV5647, LifeCam HD-3000 rolling), per camera in a heterogeneous pair, and lens presets (50° rectilinear to 120° f-theta), or set by hand: resolution, exposure (motion blur), full-well/read noise, ADC depth, gamma, rolling shutter. See *Cameras* below |
| Conditions | `manifest.py`, `postprocess.py` | Lighting presets `arena`, `stage`, `glare`, `dim`, `dark`; 120 Hz flicker integrated over each exposure (per row with a rolling shutter); crowd density; clutter |
| Disturbances | `disturbances.py`, `odometry.py` | Speed-locked vibration spectra per drivetrain (swerve 4–22 Hz band fitted to robot logs); impacts (smooth high-g spike + recovery + angular kicks; scripted or Poisson); wheel slip in `odometry0`; other robots as moving occluders; partial lens obstruction; someone tipping the robot by hand (`hand_tilt`, for calibration recordings); mid-match faults (`camfaults.py`): dust landing on a lens, camera dropouts (monocular gaps), both listed in `photonvision.json` |
| IMU devices | `imu_presets.yaml` | ideal, Pigeon 2, Pigeon 1, navX-MXP, navX2-MXP, Canandgyro, ADIS16470, ADXRS450 (heading only). Pigeon 2, navX-MXP and ADIS16470 carry values measured from public FRC robot logs (sources listed per preset; see `devTools/datasets` README, *FRC robot logs*); the others are placeholders until Phase 3's device models land |
| Robot contact and terrain | `contact.py`, `terrain.py` | Opponents that drive into the robot: rigid equal-mass boxes, corner blows that spin it, head-on hits that lift its far wheels (hit times and speeds, mass height 0.35 m and spin decay are assumed). Bumps, cable protectors and charge stations tilt and shake it |
| Scenario library | `scenarios/` | 14 scenarios covering every field year, two replaying real match traces; see [scenarios/README.md](scenarios/README.md) |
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
| Rolling shutter | yes, as 8 row bands (a frame takes 8 passes instead of 5) | yes (Cycles sweeps the rows) |
| Hardware | NVIDIA RTX only, ~28 GB install | any GPU or CPU, ~0.5 GB |

- Use **Isaac Sim** for global-shutter scenarios on RTX machines: faster, slightly lower corner
  error, and the path to physics-driven robots later.
- Use **Blender** on machines without an NVIDIA RTX GPU, and for rolling-shutter scenarios when a
  continuous row sweep matters more than speed (`rolling_shutter_2024_negative_control`).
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
- **Heterogeneous pairs.** `robot.cameras.cam1: {sensor: ..., lens: ...}` (or `cam1_sensor`)
  gives cam1 its own camera: resolution, intrinsics and distortion, color filter, noise, shutter
  and exposure, e.g. a LifeCam HD-3000 (720p color, rolling) beside an OV9281 (800p mono,
  global). What cam1 doesn't set is the pair's; mount, baseline and the trigger (frame rate,
  timestamps) stay shared. Each camera's `sensor.yaml` has its own model; `photonvision.json`
  records cam1 under `cameras.cam1` and `stereo.matched: false`. Library variations keep half the
  rigs matched and pair the rest with a camera from `variations.CAMERA_POOL` (assumed list and
  shares). The library is global shutter only: its LifeCam and OV5647 keep their lens, color and
  720p but not their rolling shutter. Not yet: cameras on separate triggers or frame rates.
- **Output size** is at most 1280x800 (`optics.MAX_RESOLUTION`). Larger sensors are scaled down with
  their whole field of view: AR0234 to 1280x800, OV2311 to 984x800.
- **Rolling shutter in Isaac.** RTX has none, so a rolling camera renders in 8 row bands, each at
  its rows' time, composited (`manifest.ROLLING_BANDS`). A pass renders one band and the other
  camera's next blur sub-sample, so a frame takes 8 passes instead of 5; each band takes one of
  the exposure's sub-sample offsets in turn. Blender sweeps the rows itself.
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

## FIRST field CAD

`field: {cad: true}` renders FIRST's official field model instead of the procedural one. FIRST's
CAD can't be committed, so it is downloaded and converted locally into `FRCSIM_FIELD_CAD`
(default `devTools/datasets/data/field_cad`, git-ignored). A scenario converts and aligns its
season on first use; to do it ahead of time:

```powershell
.venv\Scripts\python -m frcsim field convert 2022 2023 2024 2025 2026   # fetch STEP, convert to USD (~3-6 min each)
.venv\Scripts\python -m frcsim field align 2025 --variant welded
.venv\Scripts\python -m frcsim field status
```

- **Conversion.** NVIDIA's CAD converter in Isaac Sim (`render/isaac_cad.py`) turns the STEP
  into USD, keeping the CAD's appearance colors. It then lists the tag parts (FE-00083 in 2024–2026,
  FE-00081 in 2023, GE24224 on the 2024 stage), the carpet sheets, and each body's FIRST part number.
- **Alignment.** The CAD's own frame (inches, Y up, origin at field center) is fitted to the
  WPILib field frame from its tag faces (the vinyl sheets): a label-free rigid fit, with the CAD's
  tag labels used only to break the tie of a point-symmetric field. Residuals: 2023 0.3 mm,
  2024 1.6 mm rms (4.3 max), 2025 1.0 mm (2.8 max), 2026 0.1 mm. 2022 had no AprilTags: its CAD
  uses the same frame, and WPILib's unofficial 2022 tags (on the hub, hangars and terminals) must
  each lie on their element. The field is point-symmetric, so the alliance-named hangar parts
  pick the orientation with blue's end at x = 0. Its tags are WPILib's unofficial 2022 layout,
  kept as a PhotonVision-importable `frcsim/layouts/2022-rapidreact.json` (24 Tag36h11 tags,
  point-symmetric, each within 14 mm of its element face in the CAD). Labels aren't trusted: the 2025 CAD
  labels the red processor tag 16 instead of 3. FIRST publishes one CAD per season. In 2025
  and 2026 it matches the welded field; the AndyMark layouts differ from it by up to 70 mm
  (2025) and 20 mm (2026), so `cad: true` with `variant: andymark` is refused. No AndyMark field CAD is published,
  so the library's 2025 and 2026 scenarios use the welded field and its CAD.
- **Rendering.** The aligned CAD is referenced into the Isaac stage. Its tag parts and carpet
  are hidden: the manifest still draws each tag and a 10.5 in backing panel exactly at the official
  pose, plus the textured carpet. The CAD supplies the walls, field elements and tape, so the
  procedural walls, clutter and tape lines are dropped. Materials: see *Field appearance*.
  Blender can't apply those render-time edits itself, so `frcsim.cadbake` bakes them (alignment
  transform, hidden parts, materials as UsdPreviewSurface) into a self-contained
  `field.blender.<hash>.usdc` next to `field.usd`, cached by its inputs, which Blender imports
  with no unit conversion. Rolling-shutter scenarios (Blender only) can therefore use the CAD too.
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
  known SolidWorks appearance (`CAD_COLOR_CLASSES`). A color never makes a part clear: only
  drawings and name rules do. SolidWorks' default gray (CAD1EE) is mostly aluminum tube and
  hardware, such as the 2023 grid poles.
- **Albedos and per-year rules** (second pass, Dec 2026). `frcsim/photocal.py` measures each
  element against the biggest AprilTag in the same photo. The regions (photo, pixel rectangle,
  reference) are in `frcsim/field_colors.yaml`, the results in `field_colors.results.yaml`, and
  what each album shows in `docs/field_photo_notes.md`.
  - Classes chosen: alliance red (0.85, 0.18, 0.12) and blue (0.20, 0.32, 0.68) from the 2023
    grid ramps; 2026's glossy paint (0.50, 0.006, 0.017) / (0.0, 0.09, 0.63); black HDPE 0.04;
    2025 cages and reef pipes; game pieces.
  - The rules exist because the drawings alone left most alliance-colored parts gray. A drawn
    part in an alliance CAD color takes that alliance (2023 grid HDPE, 2026 paint). 2024's CAD has
    no colors, so its parts go by name (`GE24333_Red` speaker hood, ...). Parts FIRST drew once for
    both alliances go by the half of the field they stand in (2026 bumps, trench, tower, hub base).
  - Tape keeps its carpet-relative values.
  - 2024's photos are only used for hue: stage lighting and glare make their levels unreliable.
- **Polycarbonate is clear glass**: OmniGlass (thin-walled, IOR 1.58) in Isaac, full transmission
  in Blender. A preview surface with opacity 0.25 renders as a quarter-opaque white sheet. That
  veil over the grids, alliance walls and perimeter is what made frames look gray.
  FIRST's standard perimeter parts aren't in the game drawings, so an all-years rule makes the
  border and alliance-wall panels (FE-00008/9/10/12/44) clear and the CAD's white scoring table
  black fabric.
- **Raw headroom.** Renders are written as linear / 4 (`manifest.RAW_HEADROOM`) and scaled back
  before the sensor model, which clips at its own full well. Before, a bright blue clipped to
  cyan-white in the 16-bit PNG and came out gray.
- **Mono sensors** weigh R, G, B by the bare sensor's response (`mono_rgb` in
  `camera_presets.yaml`, ~flat 450–650 nm), not by photopic luminance, so red paint and bumpers
  read as bright as they do on an OV9281.
- **Instances.** RTX takes an instanced part's material from its prototype and ignores bindings
  above it, so bodies that get a drawing material are de-instanced (1004 instances in 2025). The
  2025 reef base went from albedo ~0.20 to ~0.08 in the render.

## Other robots

The five other robots in a match are published robot designs (`frcsim/robots.yaml`,
`frcsim/robots.py`), not boxes: FIRST's KitBots (2024–2026), WCP's Competitive Concepts
(2022–2025), Team 118's Everybots (2022–2026) and, as an Easter egg, Dozer. A robot's year
needn't match the field's. They block the view the way robots do: partly, through open frames;
bent and dimmed through polycarbonate; with sponsor stickers and team numbers. Arms, intakes,
climbers and elevators move.

- **CAD.** STEP converted to USD by Isaac Sim's CAD converter (as the field), Dozer from a GLB
  (`frcsim/glbusd.py`). None has an explicit license, so the files stay local
  (`devTools/datasets/data/robot_cad`, linked to `D:\frc-sim-library\local_assets\robots`); a
  machine without one draws a box for it. KitBot and WCP files download directly; Everybot and
  Dozer need a signed-in download (links in `everybot_links.md` there).
- **Placement** (`robots.prepare`, cached as `robot.place.json`): each CAD's up and forward axes
  (from robots.yaml, checked on silhouettes), origin on the floor under the box center. Keep-out
  zone volumes in the CAD are hidden.
- **Look** (`robots.instance`, per robot per dataset): alliance bumpers (the CAD's, recolored, or
  drawn around the frame) with a white team number on each side; the CAD's clear parts and 0–2
  added polycarbonate panels as glass; 2–7 sponsor stickers on outward-facing plates and the
  panels, from the local logos (`local_assets\sponsor_logos`, never committed) as cut vinyl: the
  logo's transparent areas and all its white (background, letter counters, white fills) are cut
  away, as on one-color decals, so the plate shows through.
- **Mechanisms** (robots.yaml): pivots and slides on named subassemblies, moved by
  `robots.joint_track`: holds of 0.8–4 s, moves of 0.4–1.2 s, a third of the holds stowed.
- **Assumed** (recorded in `photonvision.json` → `variation`): which design each robot is
  (uniform over the catalog), its stickers and added polycarbonate, how its mechanisms move.
  Measured: how many robots, and how they drive (real match traces).

## Venue

What the cameras see past the perimeter (`frcsim/venue.py`, `conditions.venue`). The venue kinds
come from FIRST's photo albums and robot POV video (`docs/field_photo_notes.md`):

- **gym:** light walls, wood floor, bleachers, banners, high-bay fixtures under an 8–12 m ceiling.
- **hall:** black pipe-and-drape around the field, dark high ceiling, concrete floor (2024/2025 albums).
- **arena:** steep seating on all sides and video boards. Its dimensions are assumed; no measured photos.

Every kind gets drivers, coaches and human players behind both alliance walls, referees and a
scoring table, and people in team shirts built from boxes (distant spectators are two boxes). Each
overhead lamp gets a visible glowing housing, and the field carpet stops 1.5–3.5 m past the
perimeter. Library variations draw the kind from `venue.KIND_SHARE`, an assumed share.
`conditions.background: none` drops the venue.

## Pre-rendered library

The benchmark library is pre-rendered and frozen: 130 datasets: 10 scenarios x 12
variations plus ten hard matches (3 on the 2023 field, 3 on 2024, 4 on 2026), rendered once and kept
on D:, so every evaluation sees the same frames. Each variation is reproducible from its seed
and overrides (`sim/variation.json`), but the saved copy is the reference.

```
# 1. Pool of real match windows and per-period motion limits, from the licensed FRC logs only
cd ..\datasets && ..\sim\.venv\Scripts\python -m vioconv tracepool --out D:/frc-sim-library/traces --lengths 7 9 11 15 17 32
# 2. Render (resumable; a finished dataset is skipped)
cd ..\sim && .venv\Scripts\python -m frcsim library --variations 12 --pool D:/frc-sim-library/traces/index.json --out D:/frc-sim-library/v3 --video
# (stops resumably when D: has less than --min-free-gb free, default 60; the next render overlaps
#  the previous dataset's post-processing, so up to two datasets' raw renders are on disk)
# 3. Restore EuRoC PNG frames for a tool that needs them
.venv\Scripts\python -m frcsim unpack D:/frc-sim-library/v2/spike_2024/v00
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
| Other robots' designs | uniform over `robots.yaml` (KitBot, WCP CC, Everybot, Dozer); stickers, added polycarbonate, mechanism motion | assumed |
| Second camera | matched half the time, else drawn from `CAMERA_POOL` (own sensor, lens, shutter; e.g. LifeCam HD-3000 beside an OV9281) | assumed |
| Camera mount | height +-0.10 m, tilt +-8 deg around the scenario's | assumed |
| Lighting | brightness log-normal sigma 0.2, crowd density 0.3–1.0 | assumed |

A draw is redrawn only when it is physically impossible: a robot leaving the field, driving
through field structure (`terrain.SOLID`, measured on the CAD) or through another robot (centers
closer than 0.75 m), climbing the side of a bump, or a tank path needing a turn in place. No variation is dropped because of what the cameras would see. ADXRS450 robots have a
heading but no 6-axis IMU (`imu0/heading.csv` only), as on real robots.

Frames are stored as one lossless intra-only H.264 video per camera (`mav0/camN/data.mp4`: 4:0:0
gray for mono, RGB for color), checked frame by frame against the PNGs before these are deleted;
`data.csv` still lists every frame by timestamp. Not FFV1: VLC 3's default Direct3D 11 output
draws FFV1's RGB (bgr0) with shifted channels, a strong yellow cast, and OpenCV seeks H.264 exactly
only in MP4. Sizes are within 3% of FFV1.
12 variations are ~98k stereo frames, ~170 GB and ~1 day on an RTX 5070 Ti, all rendered in Isaac.
`library_log.jsonl` records each dataset's outcome and time.

The library is published at [jnemecek/FRC-VIO-sim](https://huggingface.co/datasets/jnemecek/FRC-VIO-sim), where one
simulation at a time can be streamed or downloaded. `huggingface/publish.py` prepares and uploads it (resumable; new
runs in the library are added), `huggingface/frc_vio_sim.py` is the reader and `huggingface/CARD.md` the dataset card.
Ten simulations were rendered a second time with the cameras facing backwards (`python -m pvbench.twovio render`, in
`devTools/bench`). They are published as one simulation with four videos: `cam2` and `cam3` are the rear pair.

## Layout

```
frcsim/            package: scenario, motion, disturbances, trajectory, terrain, contact, imu (+ imu_presets.yaml),
                   odometry, camera (+ camera_presets.yaml), optics, fields, fieldcad, carpet,
                   appearance, manifest, postprocess, camfaults, export, validate, augment,
                   realtags, variations, videostore, cli
frcsim/render/     blender_scene.py (runs in Blender), isaac_scene.py and isaac_cad.py (run in Isaac Sim),
                   opencv_backend.py, *_backend.py launchers
scenarios/         scenario library (+ traces/: real match traces from licensed FRC logs, with licenses/)
tests/             pytest
docs/              images for this README
```
