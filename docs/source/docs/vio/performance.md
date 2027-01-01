# How Accurate Is VIO?

A few centimeters in a room or on a simulated field, and about 11 cm on long walks with tags in view now and then. Without tags, the error grows with distance.

:::{warning}
None of this was measured on a robot. For the accuracy, the recordings were processed on a desktop computer. Only the {ref}`speed <docs/vio/performance:Speed>` was measured on an Orange Pi 5. The robots in the simulated matches, their calibration errors and their collisions are models.
:::

Results on recordings were measured with commit [`1c9de474`](https://github.com/That-OTTER-Nav/That-OTTER-Nav/commit/1c9de474) (2026-12-31), those in simulated matches with [`cde8896f`](https://github.com/That-OTTER-Nav/That-OTTER-Nav/commit/cde8896f) (2026-12-31). Both have the same VIO.

## On Real Recordings

These are public test recordings made with a drone, a hand-held camera pair, a cart or a scooter, not with a robot. The error is the usual one for comparing such systems: the typical (RMS) distance from the true path, after the two paths are laid on top of each other as well as possible.

| Recordings | Cameras and IMU | Also with AprilTags |
|---|---:|---:|
| Drone in a machine hall and a room (EuRoC, 8 flights) | 4.8 cm | |
| The same, plus a second room with a dark, violent flight (11 flights) | 8.6 cm | |
| Walking around one room (TUM-VI, 6 recordings) | 2.0 cm | |
| 150 m walks from outdoors into a glass building (PennCOSYVIO, 4 walks) | 47 cm | 10.6 cm |
| Cart and scooter in long corridors, 80 to 239 m (VECtor, 5 drives, median, default settings) | 34 cm | |

The other rows were run without **Refine Stereo Calibration** and the **Accelerometer Noise** setting, which are on by default. With the default settings they are 6.0, 10.0 and 1.9 cm, and 27 cm for the walks, or 7.7 cm with tags.

In one space, seen again and again, VIO stays within centimeters, partly because it recognizes places. Over a long way through new places, errors add up, and there the tags made it about four times better. Darkness together with violent motion is the weak spot: one flight had an error of 37 cm.

The cart and scooter drives are the fairest test, because we never used them to develop VIO. BASALT, another research system, was at 68 cm there.

ORB-SLAM3, a leading research system, is more accurate on these recordings: 3.9 cm on the first row and 1.0 cm on the third. On the simulated matches below it lost track in 31 of 112 runs. VIO lost one in that round of 2026-12-25, and none in the newer runs below.

## In Simulated Matches

Rendered autonomous and teleoperated runs, with simulated FRC IMUs:

| | Runs | Median error | 1 run in 10 is worse than |
|---|---:|---:|---:|
| VIO with AprilTags | 101 | 1.9 cm | 4.4 cm |
| VIO without tags | 112 | 3.7 cm | 11.4 cm |
| Cameras only, without tags | 112 | 10.0 cm | 66.3 cm |

In the ten hardest matches, where opponents ram the robot, VIO with tags had a median error of 3.9 cm, and 22 cm in the worst one. The error with tags is the position on the field. The other two are measured as in the recordings above. Cameras only ran without **Refine Stereo Calibration**, which is on by default, so it may do better than this; without that and the **Accelerometer Noise** setting, VIO without tags was at 7.1 cm.

## When the Cameras Are Covered

Both images were blacked out for a while in the EuRoC recordings, at three moments in each. One second after the images came back, the median error picked up was:

| Covered for | Error | Without covering |
|---|---:|---:|
| 0.5 s | 2.8 cm | 2.4 cm |
| 1 s | 4.2 cm | 3.2 cm |
| 2 s | 7.0 cm | 4.2 cm |

This was with cameras and IMU. The IMU carries the estimate while the cameras see nothing.

## Speed

An Orange Pi 5 keeps up with about 60 stereo pairs a second at 1280x800. We timed VIO there on six simulated FRC drives with 60 images a second from each camera, while two real cameras ran their normal pipelines beside it:

| Drive | Average with IMU | Also with AprilTags | Pairs dropped at 60 a second |
|---|---:|---:|---:|
| Match, 2024 field | 9.9 ms | 10.4 ms | None |
| Autonomous, 2024 field | 10.3 ms | No tags in view | None |
| Autonomous, 2026 field | 10.6 ms | 11.2 ms | None |
| Hard match, 2024 field | 10.9 ms | 11.6 ms | None |
| Autonomous, 2023 field | 11.6 ms | 12.1 ms | None |
| Match, 2025 field | 15.1 ms | 15.5 ms | Under 2% |

- At 60 pairs a second, a new pair comes every 16.7 ms. Some pairs take longer than that, up to 38 ms here. VIO then lets up to two wait and catches up, or drops the oldest. We worked out the dropped pairs from the measured times.
- By default, VIO follows the motion in a copy 640 pixels wide, so larger images cost little more. Tags are still looked for in the full image, on the slower cores.
- Cameras only took about as long as with an IMU.
- These are the first 7 seconds of each drive, and VIO's computing time only. Getting the images from the cameras and sending the pose come on top. We have not yet run VIO on live cameras at this rate.

These times were measured with commit [`2bfd3094`](https://github.com/That-OTTER-Nav/That-OTTER-Nav/commit/2bfd3094) (2026-12-31), before the last fix to VIO.

**Compute time** and **Stereo pairs** on the VIO page show what your own device manages. [How this was measured](https://github.com/That-OTTER-Nav/That-OTTER-Nav/blob/main/devTools/bench/SPEED.md#on-the-orange-pi-5-2026-12-31)

## Compared With QuestNav

A Quest 3 was more accurate than VIO without tags. We have no headset, but [a study](https://arxiv.org/abs/2508.08642) recorded one next to a stereo camera while a person walked in a room. In the median of 16 runs the Quest 3 was 2.6 cm off and VIO 4.1 cm with its default settings. The Quest 3 was better in 15 of the 16. That camera's lenses are only 5 cm apart, which costs VIO accuracy.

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
