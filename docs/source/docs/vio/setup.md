# Setting Up VIO

## Mounting the Cameras

- **Two of the same camera, with a global shutter.** With a rolling shutter each row of the image is taken at a different time, and VIO does not correct for that.
- **Taken at the same moment.** Use cameras that trigger each other or share a trigger signal. Two ordinary USB cameras each run on their own clock, and will not work well on a moving robot.
- **Side by side, looking the same way.** Our test recordings used cameras 11 cm (EuRoC) and 10 cm (TUM-VI) apart. We have not yet tested which distance is best on a robot.
- **On one stiff plate.** If one camera turns by a fraction of a degree, the calibration no longer fits.
- **Looking at something with detail.** Avoid a view filled by the robot's own bumper or mechanisms: parts that move with the robot look as if the robot were standing still.
- **Short exposure.** Blur hides the patches VIO follows. Raise the gain rather than the exposure.

## Preparing the Cameras

On the **Cameras** page and dashboard:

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
| **Time Between Images (ms)** | Pairs taken farther apart than this are not used. Keep the default of 5 or go lower if your cameras are triggered together |
| **Video Motion Tracking Dimensions** | For VIO only: the image size in which it follows the video's motion. Smaller is faster. The default is 640 wide, or full size if the cameras give less. In our tests with 1280-wide images it was also more accurate, because full size lost track in fast motion. Do not go much below 480 wide. AprilTags are always looked for in the full image, so this does not change how far away they are seen |
| **Left Camera on the Robot** | From the robot's center on the floor to the left camera's lens, in meters and degrees |
| **Sensors** | See {ref}`Choosing a VIO Mode <docs/vio/choosing-a-mode:Choosing a VIO Mode>` |
| **IMU** | Your IMU's model. It sets how much noise VIO expects |
| **IMU Connected To** | The robot controller, whose code sends the readings, or the device That OTTER Nav runs on |
| **NetworkTables Topic** | Leave the default unless your robot code uses another topic |
| **Noise Scale** | How many times noisier than its datasheet the IMU is on a moving robot. Keep 10, which all our tests used |
| **Left Camera on the IMU** | From the IMU to the left camera. See {ref}`IMU Calibration <docs/vio/calibration:IMU Calibration>` |
| **Use AprilTags**, **Tag Size (m)** | 0.1651 m is the FRC tag: the width of the black square, without the white border |
| **Recognize Places** | Leave it on. It corrects drift when the robot comes back to a view it knows |
| **Recognize Places with XFeat** | Off by default, experimental. Knows places again with a small neural network instead of the usual method. In our recordings it made no clear difference on average, so try it on your robot and compare. It needs the NPU of an RK3588, such as the Orange Pi 5's; elsewhere VIO says that it runs without |
| **Recover Lost Features with XFeat** | Off by default, experimental. Finds features again that VIO lost, after a hit or a blurred image. In our recordings of driving robots it made no difference on average: better on some drives and worse on others. In a few recordings of a drone in violent motion it helped by about 10%. So try it on your robot and compare. It needs the same NPU, and adds about 15 ms to each frame, which can lower the frame rate |
| **Tight Camera and IMU Fusion** | Off by default. A second, slower calculation that corrects VIO about 12 times a second. When turned on, it works only while it helps: it starts when no AprilTag has been seen for half a second, and rests when one is seen. In our tests it made VIO about 13% more accurate without AprilTags, and no better with them. While working, it needs part of one more processor core |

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

- **Keep the robot still when VIO starts.** It finds which way is down from the IMU's first 0.2 seconds.
- **Drive a loop and come back.** The path should close. Then drive straight for a measured distance and compare it.
- **Start Over** drops everything VIO has learned and starts again from where the robot is.

The switch is saved. After a reboot, VIO starts by itself, so keep the robot still then too.
