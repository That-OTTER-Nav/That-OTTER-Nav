# Setting Up VIO

## Mounting the Cameras

- Use two cameras with a global shutter that can run at the same resolution. Two of the same model are best, but they don't have to match: in our simulated matches without tags, the median error was 3.0 cm with matching cameras (52 matches) and 3.9 cm with two different cameras or lenses (60 matches). With a rolling shutter each row of the image is taken at a different time, and VIO does not correct for that.
- The two images have to be taken at the same moment, so use cameras that trigger each other or share a trigger signal. Software cannot line up two cameras that each run on their own clock: at 60 images a second they are up to 8.3 ms apart. In a turn of 180° per second, 5 ms shifts one image by 0.9°, and a camera turned by that little made VIO {ref}`five to eight times worse <docs/vio/calibration:Calibrating VIO>`. **Stereo pairs** on the VIO page shows how far apart the images are.
- Mount them side by side, looking the same way. About 20 cm apart did best in our {ref}`simulations <docs/vio/setup:What We Measured: Camera Placement>`. We have not tested it on a robot.
- Put both on one stiff plate. If one camera turns by a fraction of a degree, the calibration no longer fits.
- Point them at something with detail. Avoid a view filled by the robot's own bumper or mechanisms: parts that move with the robot look as if the robot were standing still.
- Keep the exposure short, because blur hides the patches VIO follows. Raise the gain rather than the exposure.

## Preparing the Cameras

On the **Camera** page and dashboard:

1. Set both cameras to the same resolution. We suggest about 640x400: VIO compares patches over the whole image, and a larger image costs time without much gain. About 1280x800 sees tags from farther away; VIO then shrinks its own copy of the images (**Video Motion Tracking Dimensions** below).
2. {ref}`Calibrate each camera by itself <docs/calibration/calibration:Calibrating Your Camera>` at that resolution.

## Filling In the VIO Page

Open **VIO** in the sidebar. Click **Save** after changing anything.

```{image} images/setup.png
:alt: The Setup card of the VIO page
:width: 600
```

| Setting | What to enter |
|---|---|
| **Left Camera**, **Right Camera** | Left and right as seen from behind the cameras, looking the way they look |
| **Time Between Images (ms)** | Pairs taken farther apart than this are not used. The default of 5 is loose. Set it to 1 if your cameras are triggered together |
| **Video Motion Tracking Dimensions** | For VIO only: the image size in which it follows the video's motion. Smaller is faster. The default is 640 wide, or full size if the cameras give less. In our tests with 1280-wide images it was also more accurate, because full size lost track in fast motion. Do not go much below 480 wide. AprilTags are always looked for in the full image, so this does not change how far away they are seen |
| **Left Camera on the Robot** | From the robot's center on the floor to the left camera's lens, in meters and degrees |
| **Sensors** | See {ref}`Choosing a VIO Mode <docs/vio/choosing-a-mode:Choosing a VIO Mode>` |
| **IMU** | Your IMU's model. It sets how much noise VIO expects |
| **IMU Connected To** | The robot controller, whose code sends the readings, or the device That OTTER Nav runs on |
| **NetworkTables Topic** | Leave the default unless your robot code uses another topic |
| **Noise Scale** | How many times noisier than its datasheet the IMU is on a moving robot. Keep 10, which all our tests used |
| **Accelerometer Noise** | How many times noisier still the accelerometer is, which feels the robot's shaking most. Keep 10 |
| **Left Camera on the IMU** | From the IMU to the left camera. See {ref}`IMU Calibration <docs/vio/calibration:IMU Calibration>` |
| **Use AprilTags**, **Tag Size (m)** | 0.1651 m is the FRC tag: the width of the black square, without the white border |
| **Recognize Places** | Leave it on. It corrects drift when the robot comes back to a view it knows |
| **Recognize Places with XFeat** | Off by default, experimental. Knows places again with a small neural network instead of the usual method. In our recordings it made no clear difference on average, so try it on your robot and compare. It needs the NPU of an RK3588, such as the Orange Pi 5's; elsewhere VIO says that it runs without |
| **Recover Lost Features with XFeat** | Off by default, experimental. Finds features again that VIO lost, after a hit or a blurred image. In our recordings of driving robots it made no difference on average: better on some drives and worse on others. In a few recordings of a drone in violent motion it helped by about 10%. So try it on your robot and compare. It needs the same NPU, and adds about 15 ms to each frame, which can lower the frame rate |
| **Refine Stereo Calibration** | Leave it on. While driving, VIO learns what little the stereo calibration is off by, and keeps it for the next start |
| **Tight Camera and IMU Fusion** | Off by default. A second, slower calculation that corrects VIO about 12 times a second. When turned on, it works only while it helps: it starts when no AprilTag has been seen for half a second, and rests when one is seen. In our tests it made VIO about 17% more accurate without AprilTags, and no better with them. While working, it needs part of one more processor core |

:::{note}
Positions and angles follow WPILib: X forward, Y left, Z up. Turning left is a positive yaw. **A camera tilted up has a negative pitch.** The distances are to the *left* camera, not to the middle of the pair.
:::

With **Use AprilTags** on, also check the field layout in **Settings**. There can be more than one layout for a season: see {ref}`MultiTag Localization <docs/apriltag-pipelines/multitag:MultiTag Localization>`.

## Switching It On

After the {ref}`calibration <docs/vio/calibration:Calibrating VIO>`, switch on **Estimate the robot's position**.

```{image} images/status.png
:alt: The status card while VIO runs, with the pose, the path from above, and the rates
:width: 450
```

- Keep the robot still when VIO starts. It finds which way is down from the IMU's first 0.2 seconds.
- Drive a loop and come back. The path should close. Then drive straight for a measured distance and compare it.
- **Start Over** drops everything VIO has learned and starts again from where the robot is.

The switch is saved. After a reboot, VIO starts by itself, so keep the robot still then too.

## What We Measured: Camera Placement

Put the cameras about 20 cm apart, level or tilted up to about 10°, with lenses that see 70 to 100° across. We rendered six simulated drives again with one thing changed at a time. The starting point was 20 cm apart, 50 cm high, 10° up and a 70° lens:

| Changed to | Cameras and IMU | Also with AprilTags | Cameras only |
|---|---:|---:|---:|
| 6 cm apart | **87 % worse** | **67 % worse** | no clear difference |
| 10 cm apart | **41 % worse** | **26 % worse** | no clear difference |
| 30 or 40 cm apart | no clear difference | no clear difference | no clear difference |
| 50° lens | **17 % worse** | **72 % worse** | **78 % worse** |
| 100° lens | no clear difference | no clear difference | **53 % better** |
| 120° lens | no clear difference | no clear difference | **54 % better** |
| Tilted 30° up | no clear difference | **176 % worse** | **59 % worse** |
| Tilted 10° down | no clear difference | no clear difference | no clear difference |
| 25 cm high | no clear difference | no clear difference | **14 % worse** |
| 90 cm high | no clear difference | no clear difference | no clear difference |

- Without an IMU, choose a wide lens. With one, it matters little beyond 70°.
- With the cameras tilted 30° up, they saw a tag in 36 % of the images instead of 68 %.
- With two devices, each with its own cameras, averaging their poses gave 25 to 34 % less error than one device picked at random, but no less than the better of the two.
- These were six short simulated drives. The robot did not block its own view, which it can with wide lenses, low mounts and cameras tilted down. The calibration was equally good in every row, but a wide lens is harder to calibrate, and cameras far apart are harder to hold still.

Measured with commit [`cde8896f`](https://github.com/That-OTTER-Nav/That-OTTER-Nav/commit/cde8896f) (2026-12-31). [How this was measured](https://github.com/That-OTTER-Nav/That-OTTER-Nav/blob/main/devTools/placement/README.md)

## What We Measured: Settings

The defaults are a good choice. Only **Tight Camera and IMU Fusion**, which is off by default, improved on them, and only without AprilTags. Median error with the setting off and on:

| Setting | Tested on | Off | On |
|---|---|---:|---:|
| **Refine Stereo Calibration** and **Accelerometer Noise** at 10 | 112 simulated matches, no tags | 7.1 cm | 3.7 cm |
| | 101 simulated matches, with tags | 3.0 cm | 1.9 cm |
| | 5 drives with a cart and a scooter, 80 to 239 m | 166 cm | 34 cm |
| **Recognize Places** | Walking around one room, 6 recordings (average) | 5.8 cm | 2.0 cm |
| | 112 simulated matches, no tags | 7.0 cm | 7.1 cm |
| **Tight Camera and IMU Fusion** | 94 simulated matches, no tags | 4.2 cm | 3.2 cm |
| | 83 simulated matches, with tags | 2.7 cm | 2.6 cm |

- **Refine Stereo Calibration** makes the most of a calibration that is slightly off. On recordings whose calibration was already good, the two settings made no clear difference.
- **Tight Camera and IMU Fusion** did no harm with tags: compared drive by drive, the errors were equal.
- **Noise Scale:** 10 was steadier than 1. With a simulated Pigeon 2 on eight drone flights the median error was 4.6 cm with either, and the worst flight 7.8 cm at 10 and 15.2 cm at 1.
- **Accelerometer Noise:** values from 2 to 30 were no better than 10 overall. Lower ones helped on one drone flight, and made the worst simulated matches without tags worse.

Simulated matches were measured with commit [`cde8896f`](https://github.com/That-OTTER-Nav/That-OTTER-Nav/commit/cde8896f) (2026-12-31), recordings with [`1c9de474`](https://github.com/That-OTTER-Nav/That-OTTER-Nav/commit/1c9de474) (2026-12-31).

**Video Motion Tracking Dimensions,** on eight drone flights enlarged to 1280x816. The times are for one of them on a desktop, from an earlier build that was not recorded, so use them only to compare:

| Width | 1280 | 960 | 800 | 640 (default) | 480 | 320 |
|---|---:|---:|---:|---:|---:|---:|
| Average error | 3.9 cm | 3.4 cm | 3.3 cm | 3.4 cm | 3.8 cm | 9.0 cm |
| Time for each pair | 10.3 ms | 7.2 ms | 6.4 ms | 5.9 ms | 4.9 ms | not measured |

At 320, one fast flight was 41 cm off. The others stayed under 9 cm.

How this was measured: [the matches and drives](https://github.com/That-OTTER-Nav/That-OTTER-Nav/blob/main/devTools/bench/BENCHMARKS.md#simulated-frc-matches), [tight fusion](https://github.com/That-OTTER-Nav/That-OTTER-Nav/blob/main/devTools/bench/ABLATION.md#tight-fusion-at-a-slower-pace-in-the-background), [image size](https://github.com/That-OTTER-Nav/That-OTTER-Nav/blob/main/devTools/bench/SPEED.md)
