# Calibrating VIO

There are four calibrations, and they build on each other. Do them in this order:

| | What it finds | Repeat it when |
|---|---|---|
| **1. Each camera** | The lens | You change the resolution or the lens |
| **2. Stereo** | How the right camera sits next to the left one | A camera has moved, or was calibrated again |
| **3. IMU** | How the left camera is turned against the IMU, and the delay between the two | The IMU or the cameras have moved, or you change how robot code reads the IMU |
| **4. Level** | Which way is up on the robot | The IMU has moved. Do it before each event |

The first is the {ref}`normal camera calibration <docs/calibration/calibration:Calibrating Your Camera>`, done once for each camera at the resolution you will use. VIO is only as good as this step, so take your time with it.

## Stereo Calibration

Choose both cameras on the VIO page and save. The **Stereo Calibration** card has two types to choose from:

| | Snapshots | Recording |
|---|---|---|
| **Finds how the right camera sits next to the left one** | Yes | Yes |
| **Refines both lenses for VIO** | Yes | No |
| **Finds how the left camera is turned against the IMU, and the delay between the two** | No | Yes, with **Cameras and IMU** as the mode |
| **Measures the distance from the IMU to the left camera** | No | Yes, with **Cameras and IMU** as the mode |
| **What moves** | The board | The robot, or the plate with the cameras and the IMU |
| **Board** | Any | ChArUco only |
| **Takes** | About 20 pictures | About 30 seconds |

Without an IMU, use Snapshots. With one, do the Recording first and Snapshots after it: the Recording replaces the {ref}`IMU calibration <docs/vio/calibration:IMU Calibration>`, and Snapshots replace only its stereo part. The other way round, the Recording drops the refined lenses.

### Snapshots

1. Describe the board. Measure **Pattern Spacing** on the print with calipers. It sets the scale of everything VIO measures: if it is 1 % wrong, so is every distance.
2. Click **Start Calibration**. Both cameras' images appear.
3. Hold the board where both cameras see it. The page counts the corners seen by each camera and by both, and says when the board is ready.
4. Hold it still, or better, lean it on something, and click **Take Snapshot**.
5. Repeat about 20 times (8 is the least). Move the board to another part of the images, tilt it, and change its distance each time. The maps under the images show where the board has been: fill them, the edges and corners too. In our tests that mattered more than the number of snapshots. **Remove Last** drops a bad one.
6. Click **Finish Calibration**.

Any board from the list works. The calibration starts from each camera's own and refines the focal lengths and image centers of both together, for VIO only: the camera calibrations stay as they are. Snapshots that do not fit the others, because of blur or movement, are left out.

Then check the result:

- **Distance between the cameras**: measure it between the centers of the lenses. It should agree within a few millimeters.
- **Snapshots used**: if many were left out, the board moved or the light was poor. Repeat it.
- **Row error**: how well the two images line up:

| Row error | |
|---|---|
| Below 0.5 px | Good |
| 0.5 to 1 px | Usable, but worth repeating |
| Above 1 px | Repeat it |

### Recording

1. If you use an IMU, choose **Cameras and IMU** first, and check that {ref}`its readings <docs/vio/imu:Checking the Readings>` arrive.
2. Describe the board, as above. It has to be a ChArUco board.
3. Fix the board in place, 0.5 to 1 m from the cameras, and click **Start Recording**.
4. Move the robot, or the plate that holds the cameras and the IMU together. Tilt, turn and shift it, smoothly but briskly, for about 30 seconds. Keep the board in both images.
5. When all bars are full, click **Finish Recording**. Calculating can take a minute.
6. Check that the distances fit the robot, then click **Use These Values**. Nothing is saved before that.

A distance the motion did not show is marked as not measured, and keeps the value you entered in the setup.

If you are told that left and right are swapped, exchange the two cameras in the setup.

### What We Measured: Stereo Calibration

Calibrate the pair, even if the cameras look parallel. With one camera turned sideways by less than a degree, VIO was five to eight times worse without the calibration. We ran 11 recorded drone flights (EuRoC) again, telling VIO different things about the same cameras:

| What VIO was told | Cameras and IMU: median error | Cameras only: median error |
|---|---:|---:|
| Calibrated | 8 cm | 14 cm |
| Not calibrated, one camera really 0.8° off **sideways** | 40 to 62 cm | 65 to 100 cm |
| Not calibrated, one camera really 0.8° off **up or down** | 6 cm | 10 cm |

- A sideways error is the harmful one, because it changes every distance VIO measures. The two figures are for a camera turned one way and the other.
- VIO corrects a small tilt up or down, or about the viewing direction, by itself while it runs. Calibrating gained nothing there on this rig, but you cannot know beforehand which way your cameras are off.
- **Refine Stereo Calibration** was on throughout. It learns small errors that are left, but 0.8° sideways is too much for it.
- The 0.8° up and down is how these cameras really sit, and the sideways angle was added in the calculation. "Calibrated" is the recordings' own calibration, not one made on this page. We tested no large tilt.

Measured with commit [`1c9de474`](https://github.com/That-OTTER-Nav/That-OTTER-Nav/commit/1c9de474) (2026-12-31). [How this was measured](https://github.com/That-OTTER-Nav/That-OTTER-Nav/blob/main/devTools/bench/BENCHMARKS.md#what-the-calibrations-are-worth)

## IMU Calibration

Skip this if you did the {ref}`Recording <docs/vio/calibration:Recording>` with the IMU: it has found the same.

You need the stereo calibration, and robot code that is sending {ref}`readings you have checked <docs/vio/imu:Checking the Readings>`.

The cameras and the IMU have to turn as one. Turn the whole robot, or take off the plate if both are mounted on it. Driving is not enough, because it turns the robot about one axis only.

1. Choose **Cameras and IMU**, choose the IMU, enter the distances from the IMU to the left camera, and save.
2. Point the cameras at something with detail, in good light, and click **Start Calibration**.
3. Turn it back and forth in all three directions at a steady pace: nod up and down, turn left and right, tilt side to side. Avoid jerks and blur.
4. Go on until all three bars are full. The page shows a result earlier, but it still gets better.
5. Click **Finish Calibration**. The angles are filled in for you.

```{image} images/imu-calibration.png
:alt: The IMU calibration while it runs, with a bar for each direction and the result so far
:width: 600
```

| Result | What to look for |
|---|---|
| **Camera on the IMU** | Do the angles match how the parts are mounted? An IMU lying flat with X forward, and cameras looking straight ahead, give angles near 0 |
| **Repeatability of the angles** | How well the measurements agree. In our tests the true error was larger, 0.1 to 0.25° |
| **Added to the images' time** | The delay between images and IMU readings. VIO keeps correcting it while it runs |
| **Left over between camera and gyro** | What the calibration cannot explain. It was 1.08 °/s in the example above, in the middle of a run |

If the angles look wrong by 90° or 180°, that may be how your IMU sits: its axes are its own. If they change a lot when you repeat the calibration, check the units and signs of the readings.

### What We Measured: IMU Calibration

With the IMU 1.7° off square, calibrating cut the error by 46 %, from 14 to 8 cm in the median. It was better in all 11 of the flights used for the stereo calibration above.

- On three of the flights the calibration's angles were 0.14 to 0.23° from the recordings' own, and the delay was within 0.1 ms.
- The angle matters more than which IMU you have. In a test with a simulated Pigeon 2 on eight flights, an IMU turned by 2° without VIO knowing made the error 13 to 107 % larger (an earlier build that was not recorded). {ref}`Different IMUs <docs/vio/imu:What We Measured: IMUs>` differed much less.
- These are drone flights, not a robot.

Measured with commit [`1c9de474`](https://github.com/That-OTTER-Nav/That-OTTER-Nav/commit/1c9de474) (2026-12-31). [How this was measured](https://github.com/That-OTTER-Nav/That-OTTER-Nav/blob/main/devTools/bench/BENCHMARKS.md#what-the-calibrations-are-worth)

## Level Calibration

VIO has to know which way is up. When it starts at rest, the IMU shows that. When it has to start while the robot drives, for example because the device restarted during a match, the IMU also feels the robot's own acceleration, and VIO can be off by several degrees. This calibration finds out ahead of time and remembers it, also when the device is switched off.

You need the other calibrations first, and **Cameras and IMU** as the mode.

1. Put the robot on a **level floor**, on its wheels, as it will drive. Not on a cart or on blocks.
2. On the **Level Calibration** card, click **Start Calibration** and leave the robot alone for a few seconds.
3. Click **Finish Calibration** when the page says that it is done.

If the robot cannot stand still, drive it around on the level floor for 20 seconds instead. It takes the average, so a little rocking does no harm. Carrying the robot does not work.

Do not calibrate on a ramp or a bump: VIO would take the slope for level. Driving over a bump is fine. The page warns if the result is more than 5° from the camera's angles on the robot or, if you did not enter those, from the way an IMU usually sits.

| Result | What to look for |
|---|---|
| **Tilting meanwhile** | Close to 0 when standing still. It does not show whether the floor was level |
| **Away from the camera's angles on the robot** | How far the result is from the angles you entered under **Left Camera on the Robot**. More than a few degrees means that those angles are wrong, or that the robot did not stand level |

The result is forgotten when you choose another IMU, or when a new IMU calibration finds that it sits differently. Without a result, VIO goes by the angles of **Left Camera on the Robot**.

If VIO has to start while the robot drives over a bump, "level" is wrong for that moment. VIO notices the slope from the images within a second or two, and at once if it sees an AprilTag.

Whenever you can, let the robot stand still while VIO starts.

### What We Measured: Level Calibration

It helps when VIO has to start while the robot moves, and most on a flat floor. Median error in short clips from simulated 2026 matches that begin in motion, without AprilTags:

| Start | After | Without level calibration | With it |
|---|---|---:|---:|
| On the flat | 1 s | 8.2 cm | 3.6 cm |
| | 3 s | 15.2 cm | 11.5 cm |
| On a 15° bump | 1 s | 13.7 cm | 11.7 cm |
| | 3 s | 14.9 cm | 10.9 cm |

- On a bump with AprilTags in view it brought no gain, because a tag shows the slope by itself.
- It is not used when VIO starts at rest.
- After standing still in real recordings, "up" was 0.3° off in the median and 1.0° at worst.
- We tested carrying a calibration from one start to the next in simulation only.

These results are from an earlier build that was not recorded. [How this was measured](https://github.com/That-OTTER-Nav/That-OTTER-Nav/blob/main/vio-core/PHASE3_STATUS.md#level-calibration)

## Is It Good?

Switch VIO on with **Use AprilTags** off, drive a loop, and stop exactly where you began. The pose should come back close to where it started. If it does not:

- If all distances are too long or too short, the board's pattern spacing was wrong, or the camera calibrations are poor.
- If the path bends when the robot drives straight, repeat the stereo calibration.
- If it is good while driving straight and bad in turns, check **Left Camera on the Robot**, then the IMU calibration.
