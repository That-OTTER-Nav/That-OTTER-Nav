# Scenario library

A scenario file plus its `seed` reproduces a dataset. `python -m frcsim library` renders all of
them (`--seeds 1 2 3` for several seeds each, `--only NAME ...` for a subset);
`tests/test_library.py` checks that each one builds, stays on the field and keeps clear of
tag-bearing structures, and that every WPILib field year is covered.

| Scenario | Field | Drivetrain, IMU | Conditions and disturbances |
|---|---|---|---|
| `spike_2024` | 2024 CAD | swerve, navX2 | arena; the Phase 5 spike (validated, see ../README.md) |
| `rolling_shutter_2024_negative_control` | 2024 | swerve, navX2 | spike path with a 12 ms rolling-shutter readout (Blender) |
| `teleop_trace_2024` | 2024 CAD | swerve, replayed real teleop (2204 q59), ADIS16470 | OV9782 color, 100° lens; 2 other robots |
| `auto_trace_2024` | 2024 CAD | swerve, replayed real autonomous (1741 Columbus q57), navX-MXP | OV9281 mono, 70° lens; 1 other robot |
| `auto_2022_rapidreact_tank` | 2022 CAD, unofficial WPILib tags | tank, ADXRS450 (heading only) | dim |
| `auto_2023_chargedup_tank` | 2023 CAD (16h5) | tank, navX-MXP | AR0234 color, 70° lens; arena, 1.2x vibration |
| `teleop_2025_welded_reef` | 2025 welded CAD | swerve, Pigeon 2 | OV9281 mono, 70° lens; stage lighting, 3 other robots, random impacts, dust lands mid-run |
| `auto_2025_welded_coral` | 2025 welded CAD | swerve, Canandgyro | OV9782 color, 70° lens; glare, 120 Hz flicker |
| `auto_2026_welded_tower` | 2026 welded CAD | swerve, ADIS16470 | OV2311 mono, 50° lens; crosses the bumps; dim, flicker, 3 ms exposure, camera dropouts (monocular gaps) |
| `auto_2026_welded_tank` | 2026 welded CAD | tank, Pigeon 2 | OV9281 mono, 120° f-theta lens; crosses the bumps; smudged left lens, 1.5x vibration |
| `vo_pretag_loop` | none (pre-tag) | swerve, navX2 | no tags, 2x vibration, random impacts, crowd |
| `teleop_2026_hard_bumps` | 2026 welded CAD | swerve, replayed real 2026 match play | hard match: over the bumps to collect, turn and score, with two defenders driving into the robot |
| `teleop_2024_hard_trace` | 2024 CAD | swerve, replayed fast real teleop | hard match: two defenders on a flat field |
| `teleop_2023_hard_cable_tank` | 2023 CAD (16h5) | tank | hard match: three scoring cycles over the cable protector and past the charge station, two defenders |

In the three hard-match scenarios two opponents drive into the robot every 2-5 s, much more often than
measured (0.07 Hz), on purpose. Some meet it head on, which stops it and lifts its back wheels; most
hit a corner, which spins it. `frcsim/contact.py` plans the blows when a variation is drawn and works
out the push, spin and lift from both robots' motion as rigid boxes of equal mass; how often and how
fast they come, the height of the mass and how long a spin lasts are assumed. The opponents are in the
video, and the robot's wheels keep turning through a blow, so wheel odometry misses it. The 2026 runs
replay windows of real 2026 matches that cross a bump two to four times and hardly retrace themselves
(`python -m vioconv tracepool --season 2026`; those logs carry no license, so the traces stay local,
and without them the scenario's own route is driven).

`terrain: true` makes the wheels follow the ground measured on the field CAD (`frcsim/terrain.py`):
the robot tilts on ramps, leaves the ground at speed and lands. The cameras, the ground truth and the
IMU all get the motion of terrain and blows. A hit turns the robot for real and the driver steers
back; it adds no gyro error of its own, because match logs show none.

## Schema

Every key is optional; defaults are in `frcsim/scenario.py` (`DEFAULTS`). Units: meters,
degrees, seconds, unless a key says otherwise.

```yaml
name: my_scenario            # default: file name
seed: 1234                   # --seed overrides
description: free text       # copied into photonvision.json notes
library: true                # false: skipped by `frcsim library`
hard_match: false            # true: variations add two defenders and draw the faster real motion
field:
  year: 2024                 # 2022..2026 (2022 has no tags), or null for a pre-tag field
  variant: welded            # 2025/2026: welded | andymark
  tags: true                 # false: same field without tags
  cad: true                  # FIRST's field CAD (Isaac; 2023, 2024, 2025/2026 welded); see ../README.md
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
    trace_window_s: [30, 60] # optional: replay only this part of the trace (trace time, s)
    smooth_s: 0.05
    ease_s: 0                # trace: speed up from and slow down to standstill over this long, s
  imu: {preset: navx2_mxp, offset_m: [0, 0, 0.15], yaw_deg: 0, overrides: {rate_hz: 200}}
  cameras:
    mount: {xyz_m: [0.25, 0, 0.45], tilt_up_deg: 15, yaw_deg: 0, roll_deg: 0}
    baseline_m: 0.10
    sensor: ov9281           # preset (camera_presets.yaml): resolution, color, cfa, bit_depth, shutter, noise, qe
    lens: wide_100           # preset name, or {preset: ..., projection, hfov_deg, blend, vignetting_power,
                             #   blur_px: [center, corner], lateral_ca_px}; replaces hfov_deg and distortion
    resolution: [1280, 800]
    hfov_deg: 70             # without lens: pinhole
    fps: 60
    exposure_ms: 1.0
    distortion: [k1, k2, p1, p2, k3]   # without lens
    shutter: {type: global}  # or {type: rolling, readout_ms: 12}
    color: gray              # gray | color
    cfa: RGGB                # color: RGGB | BGGR | GRBG | GBRG
    bit_depth: 10            # ADC; omit for none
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
  random_impacts: {rate_hz: 0.2, dv_range: [0.2, 1.0], peak_g_range: [3, 12], kick_dps: 60,
                   return_s: 0, hop_range: null}   # return_s: driver steers back; hop_range (m/s): hits rock the robot
  terrain: false             # wheels follow the field's bumps (2023, 2026); hop_range needs it
  wheel_slip: {scale_error_sigma: 0.02, slip_rate_hz: 0.1}   # see frcsim/odometry.py; SLIP there is measured
  occluders: {random_robots: 2, robots: [{segments: [...], size_m: [0.9, 0.9, 1.0], delay_s: 0}]}
  dust: [{cam: cam0, t_s: 12.0, radius_px: 30, opacity: 0.6}]   # a speck lands mid-run (xy_px optional)
  random_dust: {count: 1, cams: [cam0, cam1], radius_px: [12, 45], opacity: [0.35, 0.8]}
  dropouts: [{cam: cam1, t0_s: 5.0, t1_s: 6.5}]   # the camera delivers no frames
  random_dropouts: {rate_hz: 0.1, duration_s: [0.2, 2.0], both: false}   # both: false keeps one camera alive
  lens_obstruction: {coverage: 0.1, cams: [cam0], opacity: 0.85}
render: {backend: isaac, engine: cycles, samples: 32, denoise: true, max_frames: null}  # isaac | blender (rolling shutter) | opencv
outputs: {gt_rate_hz: 200, odometry_rate_hz: 50, images: true}
```
