# How Accurate Is VIO?

A few centimeters in a room or on a simulated field, and about 14 cm on long walks with tags in view now and then. Without tags, the error grows with distance.

:::{warning}
None of this was measured on a robot. For the accuracy, the recordings were processed on a desktop computer. Only the {ref}`speed <docs/vio/performance:Speed>` was measured on an Orange Pi 5. The robots in the simulated matches, their calibration errors and their collisions are models.
:::

## On Real Recordings

These are public test recordings made with a drone, a hand-held camera pair, a cart or a scooter, not with a robot. The error is the usual one for comparing such systems: the typical (RMS) distance from the true path, after the two paths are laid on top of each other as well as possible.

| Recordings | Cameras and IMU | Also with AprilTags |
|---|---:|---:|
| Drone in a machine hall and a room (EuRoC, 8 flights) | 5.5 cm | |
| The same, plus a second room with a dark, violent flight (11 flights) | 10.3 cm | |
| Walking around one room (TUM-VI, 6 recordings) | 2.0 cm | |
| 150 m walks from outdoors into a glass building (PennCOSYVIO, 4 walks) | 95 cm | 13.9 cm |
| Cart and scooter in long corridors, 80 to 239 m (VECtor, 5 drives, median) | 35 cm | |

In one space, seen again and again, VIO stays within centimeters, partly because it recognizes places. Over a long way through new places, errors add up, and there the tags made it about seven times better. Darkness together with violent motion is the weak spot: one flight had an error of 49 cm.

The cart and scooter drives are the fairest test, because we never used them to develop VIO. BASALT, another research system, was at 68 cm there.

ORB-SLAM3, a leading research system, is more accurate on these recordings: 3.9 cm on the first row and 1.0 cm on the third. On the simulated matches below it lost track in 31 of 112 runs, where VIO lost one.

## In Simulated Matches

Rendered autonomous and teleoperated runs, with simulated FRC IMUs:

| | Runs | Median error | 1 run in 10 is worse than |
|---|---:|---:|---:|
| VIO with AprilTags | 101 | 2.3 cm | 7.0 cm |
| VIO without tags | 112 | 3.7 cm | 12.6 cm |
| Cameras only, without tags | 112 | 9.9 cm | 64.9 cm |

In the ten hardest matches, where opponents ram the robot, VIO with tags had a median error of 4.4 cm. The error with tags is the position on the field. The other two are measured as in the recordings above. Cameras only ran without **Refine Stereo Calibration**, which is on by default, so it may do better than this; without that and the **Accelerometer Noise** setting, VIO without tags was at 7.6 cm.

## When the Cameras Are Covered

Both images were blacked out for a while in the EuRoC recordings, at three moments in each. One second after the images came back, the median error picked up was:

| Covered for | Error | Without covering |
|---|---:|---:|
| 0.5 s | 3.2 cm | 3.1 cm |
| 1 s | 4.7 cm | 3.6 cm |
| 2 s | 8.0 cm | 4.5 cm |

This was with cameras and IMU. The IMU carries the estimate while the cameras see nothing.

## Speed

We timed VIO on an Orange Pi 5 with two cameras running their normal pipelines beside it. At 30 pairs a second, there are 33 ms for each pair. VIO needed 10 to 15 ms on average:

| Images | Recording | Average | 1 pair in 20 takes longer than | Slowest |
|---|---|---:|---:|---:|
| 752x480 | Machine hall (MH_02) | 14.8 ms | 23 ms | 35 ms |
| | Room (V1_01) | 9.8 ms | 13 ms | 21 ms |
| | Room, faster flight (V1_02) | 11.7 ms | 18 ms | 27 ms |
| | Room, violent flight (V2_03) | 12.2 ms | 18 ms | 24 ms |
| 1280x816 | Machine hall (MH_02) | 15.4 ms | 25 ms | 32 ms |
| | Room, faster flight (V1_02) | 12.3 ms | 17 ms | 30 ms |

- These are the first 20 seconds of recorded drone flights, with cameras and IMU. Cameras only took about as long.
- The larger images cost little more, because VIO follows the motion in a copy 640 pixels wide by default.
- No tags were in these recordings. The search for them runs beside VIO, on the slower cores.
- This is VIO's computing time only. Getting the images from the cameras and sending the pose come on top.

**Compute time** and **Stereo pairs** on the VIO page show what your own device manages. [How this was measured](https://github.com/That-OTTER-Nav/That-OTTER-Nav/blob/main/devTools/bench/SPEED.md#on-the-orange-pi-5-2026-12-31)

## Compared With QuestNav

A Quest 3 was more accurate than VIO without tags. We have no headset, but [a study](https://arxiv.org/abs/2508.08642) recorded one next to a stereo camera while a person walked in a room. In the median of 16 runs the Quest 3 was 2.6 cm off and VIO 7.2 cm, or 4.3 cm with the two corrections that are now on by default. That camera's lenses are only 5 cm apart, which costs VIO accuracy.

Nothing like this exists for a driving robot, with its impacts and vibration, and how often each of them fails in a match is not known. The [comparison](https://github.com/That-OTTER-Nav/That-OTTER-Nav/blob/main/devTools/bench/QUESTNAV.md) lists every source and assumption.

## Where to Find the Other Results

Each page ends with what we measured for the choices on it:

- {ref}`Choosing a mode <docs/vio/choosing-a-mode:Choosing a VIO Mode>`
- {ref}`Camera placement <docs/vio/setup:What We Measured: Camera Placement>` and {ref}`settings <docs/vio/setup:What We Measured: Settings>`
- {ref}`IMUs <docs/vio/imu:What We Measured: IMUs>`
- What the {ref}`stereo <docs/vio/calibration:What We Measured: Stereo Calibration>`, {ref}`IMU <docs/vio/calibration:What We Measured: IMU Calibration>` and {ref}`level <docs/vio/calibration:What We Measured: Level Calibration>` calibrations are worth

## More Detail

- [All results, with the other systems and how they were measured](https://github.com/That-OTTER-Nav/That-OTTER-Nav/blob/main/devTools/bench/BENCHMARKS.md)
- [What each part of VIO adds, and what it costs](https://github.com/That-OTTER-Nav/That-OTTER-Nav/blob/main/devTools/bench/ABLATION.md)
- [How the filter works and how its settings were chosen (PDF)](https://github.com/That-OTTER-Nav/That-OTTER-Nav/blob/main/vio-core/docs/vio-methods.pdf)
