# Scenario library

A scenario file plus its `seed` reproduces a dataset. `python -m frcsim library` renders all of
them (`--seeds 1 2 3` for several seeds each, `--only NAME ...` for a subset);
`tests/test_library.py` checks that each one builds, stays on the field and keeps clear of
tag-bearing structures, and that every WPILib field year is covered.

| Scenario | Field | Drivetrain, IMU | Conditions and disturbances |
|---|---|---|---|
| `spike_2024` | 2024 | swerve, navX2 | arena; the Phase 5 spike (validated, see ../README.md) |
| `rolling_shutter_2024_negative_control` | 2024 | swerve, navX2 | spike path with a 12 ms rolling-shutter readout |
| `teleop_trace_2024` | 2024 | swerve (replayed trace), Pigeon 2 | 2 other robots |
| `auto_2022_rapidreact_tank` | 2022 (no AprilTags) | tank, ADXRS450 (heading only) | dim |
| `auto_2023_chargedup_tank` | 2023 (16h5) | tank, navX-MXP | arena, 1.2x vibration |
| `teleop_2025_welded_reef` | 2025 welded | swerve, Pigeon 2 | stage lighting, 3 other robots, random impacts |
| `auto_2025_andymark_coral` | 2025 AndyMark | swerve, Canandgyro | glare, 120 Hz flicker |
| `auto_2026_welded_tower` | 2026 welded | swerve, ADIS16470 | dim, flicker, 3 ms exposure |
| `auto_2026_andymark_tank` | 2026 AndyMark | tank, Pigeon 2 | lens distortion, smudged left lens, 1.5x vibration |
| `vo_pretag_loop` | none (pre-tag) | swerve, navX2 | no tags, 2x vibration, random impacts, crowd |

## Schema

Every key is optional; defaults are in `frcsim/scenario.py` (`DEFAULTS`). Units: meters,
degrees, seconds, unless a key says otherwise.

```yaml
name: my_scenario            # default: file name
seed: 1234                   # --seed overrides
description: free text       # copied into photonvision.json notes
library: true                # false: skipped by `frcsim library`
field:
  year: 2024                 # 2022..2026 (2022 has no tags), or null for a pre-tag field
  variant: welded            # 2025/2026: welded | andymark
  tags: true                 # false: same field without tags
  mesh: path/to/field.glb    # optional local field CAD (glTF/OBJ/STL/FBX), Blender backend
timing: {start_s: 1.0, lead_s: 0.5, hold_s: 0.5, duration_s: null}   # robot rests lead_s before moving
robot:
  drivetrain: swerve         # swerve | tank
  frame_m: [0.8, 0.8, 0.25]
  motion:
    type: path               # path | trace
    max_speed: 2.0           # m/s
    max_accel: 3.0           # m/s^2
    max_lateral_accel: 3.0   # m/s^2, limits speed in turns
    pause_s: 0.3             # stop between segments
    segments:                # the robot stops at the end of each segment
      - waypoints: [[x, y], ...]
      - {waypoints: [...], reverse: true, max_speed: 1.0}   # tank: drive backward
    heading: tangent         # tangent | {fixed_deg: 180} | {keyframes: [[t_s, deg], ...]} (swerve)
    trace_csv: traces/x.csv  # type: trace; rows t, x, y, yaw (rad, or trace_yaw_degrees: true)
    smooth_s: 0.05
  imu: {preset: navx2_mxp, offset_m: [0, 0, 0.15], yaw_deg: 0, overrides: {rate_hz: 200}}
  cameras:
    mount: {xyz_m: [0.25, 0, 0.45], tilt_up_deg: 15, yaw_deg: 0, roll_deg: 0}
    baseline_m: 0.10
    resolution: [1280, 800]
    hfov_deg: 70
    fps: 60
    exposure_ms: 1.0
    distortion: [k1, k2, p1, p2, k3]
    shutter: {type: global}  # or {type: rolling, readout_ms: 12}
    color: gray              # gray | color
    noise: {full_well_e: 8000, read_noise_e: 3.0, gamma: 2.2}
conditions:
  lighting: arena            # arena | stage | glare | dim | dark
  brightness: 1.0
  flicker: {hz: 120, depth: 0.0}
  motion_blur: true
  crowd_density: 0.5         # 0..1
  clutter: 12                # props on the carpet, kept off the robot's path
  background: stands         # stands | none
disturbances:
  vibration: {preset: auto, scale: 1.0}     # auto = drivetrain; none | swerve | tank
  impacts: [{t: 4.0, dv_mps: 0.5, direction_deg: 90, peak_g: 8, recover_s: 0.25, kick_dps: [0, 0, 40]}]
  random_impacts: {rate_hz: 0.2, dv_range: [0.2, 1.0], peak_g_range: [3, 12], kick_dps: 60}
  wheel_slip: {scale_error_sigma: 0.02, slip_rate_hz: 0.1}   # see frcsim/odometry.py
  occluders: {random_robots: 2, robots: [{segments: [...], size_m: [0.9, 0.9, 1.0], delay_s: 0}]}
  lens_obstruction: {coverage: 0.1, cams: [cam0], opacity: 0.85}
render: {backend: blender, engine: cycles, samples: 32, denoise: true, max_frames: null}
outputs: {gt_rate_hz: 200, odometry_rate_hz: 50, images: true}
```
