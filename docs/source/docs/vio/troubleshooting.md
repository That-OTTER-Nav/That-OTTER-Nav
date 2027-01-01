# VIO Troubleshooting

Look at the VIO page first. It shows what is wrong as a warning, and the rates below the path tell you which part is missing.

## Messages on the VIO Page

| Message | What to do |
|---|---|
| **The VIO library did not load on this device** | This build of That OTTER Nav has no VIO for your coprocessor. Install one made for it |
| **No images from the left (or right) camera** | Check the cable, and that the camera works on the dashboard |
| **The two cameras' images are never taken within ... ms of each other** | Raise the frame rate of at least one camera, so that its images fall closer to the other's. That is better than raising the limit: at 3 m/s, 5 ms is already 1.5 cm |
| **The cameras run at different resolutions** | Set both to the same one |
| **The left (or right) camera is not calibrated at ...** | {ref}`Calibrate it <docs/calibration/calibration:Calibrating Your Camera>` at the resolution it runs at |
| **The two cameras have no stereo calibration yet**, or one that no longer fits | Do the {ref}`stereo calibration <docs/vio/calibration:Stereo Calibration>`. It has to be repeated when you change a camera, its resolution or its calibration |
| **No IMU readings on ...** | Is the robot connected, and robot code running? Is the topic the same in both places? |
| **The IMU readings come too slowly** | Send them from a {ref}`Notifier <docs/vio/imu:Sending IMU Readings>`, not `robotPeriodic`, and raise the IMU's own update rate |
| **Many IMU readings are missing** | Send them from a {ref}`Notifier <docs/vio/imu:Sending IMU Readings>`, not `addPeriodic`, which waits while the robot's main loop is busy |
| **The values on ... are not IMU readings VIO can use** | Send them with PhotonLib's `PhotonVio`, or check your message against the format |
| **Too little to see: the cameras cannot measure the motion** | Darkness, blur, a blank wall, or something covering a lens. It is normal for a moment |
| **The estimator failed and started over** | Usually wrong units, axes or calibration. {ref}`Check the readings <docs/vio/imu:Checking the Readings>` |

## The State Does Not Reach Running

- **Waiting for the IMU**: no usable readings have arrived. The messages above say why.
- **Waiting for an AprilTag**: no tag has been accepted yet. Point the left camera at one: VIO looks for tags in its image only. Check the field layout, the tag size, and that the tag is of the 36h11 family. To test without tags, switch **Use AprilTags** off.

## Robot Code Gets Nothing

If the VIO page shows a pose but `getStatus()` stays `UNAVAILABLE`, robot code is listening for another hostname. Compare the one you gave to `PhotonVio` with **Settings → Network**, or look in AdvantageScope which names are under `/photonvision/vio`. {ref}`More about the hostname <docs/vio/robot-code:Using VIO in Robot Code>`

## The Pose Is Wrong

| What you see | Likely cause |
|---|---|
| Runs away as soon as VIO starts, even at rest | IMU units, a wrong sign, or gravity removed from the readings |
| Starts tilted, or drifts from the start | The robot was moving when VIO started. Keep it still and click **Start Over** |
| Distances are off by the same percentage everywhere | The calibration board's pattern spacing |
| Good on the straight, bad in turns | **Left Camera on the Robot**, or the IMU calibration |
| The position on the field is off, always by the same amount | **Left Camera on the Robot**, or the wrong field layout |
| Good at first, worse after hard hits | A camera has shifted on its mount. Repeat the stereo calibration |
| Stands still or lags while the robot drives | The cameras mostly see parts of the robot |
| Jumps now and then, with **Recognize Places** on | Views that look alike. Switch it off and compare |

## It Is Too Slow

The **Stereo pairs** rate and the **Compute time** show how well the coprocessor keeps up.

- Choose smaller **Video Motion Tracking Dimensions** on the VIO page, down to about 480 pixels wide. The default is 640. AprilTags still use the full image, and no new calibration is needed.
- Or lower the cameras' resolution, then calibrate again at the new one.
- Give the two VIO cameras a cheap pipeline, such as driver mode. Their own pipelines run as well, and VIO looks for tags by itself.
- Take other cameras off this coprocessor.

## Reading the Logs

While VIO is on, That OTTER Nav logs its poses and diagnostics by itself. Click **Download Logs** on the VIO page, unpack the zip file, and open the newest `.wpilog` file in [AdvantageScope](https://docs.advantagescope.org). Look under `NT:/photonvision/vio/<hostname>`. The `diagnostics` tell you where to look next:

| What the log shows | What it means |
|---|---|
| `warnings` is not empty | The same messages as on the VIO page, {ref}`explained above <docs/vio/troubleshooting:Messages on the VIO Page>` |
| `imuHz` drops to 0 | Robot code stopped sending, or the network failed. After half a second VIO stops giving poses and `status` is `waitingForImu`. It starts over when the readings are back, {ref}`and needs its place on the field again <docs/vio/robot-code:When IMU Readings Stop>` |
| `imuMissing` is above 0.2, or `imuLongestGapMs` is often above 20 | Robot code sends the readings too irregularly. {ref}`Use a Notifier <docs/vio/imu:Sending IMU Readings>` |
| `leftFps` or `rightFps` drops | The camera or its cable |
| `pairFps` is lower than both | The images are not taken together. Compare `skewMs` with the page's limit |
| `droppedPairs` rises, or `latencyMs` is far above `computeMs` | {ref}`It is too slow <docs/vio/troubleshooting:It Is Too Slow>` |
| `inliers` falls close to 0, or `voLost` is true | The cameras saw too little at that moment |
| `tagsSeen` is above 0 but `tagsUsed` stays 0 | `tagOutcome` says why. Often the wrong field layout, tag size or **Left Camera on the Robot** |
| `gyroBias` or `accelBias` keeps growing | IMU units, axes or calibration. Compare with `vio/imu/gyro` and `vio/imu/accel`, which are the readings as they arrived |
| `disparityOffsetPx` jumps | A camera was knocked. Repeat the stereo calibration |
| `restarts` rises | The IMU readings stopped for more than half a second (see `imuHz`), or the estimator failed. If it failed, record the problem, as below |

The logs hold no images. The oldest are deleted by themselves.

## Recording a Problem

A recording lets you, or whoever helps you, replay exactly what the robot saw.

1. With VIO on and the robot still, click **Start Recording** on the VIO page. Wait a second.
2. Make the problem happen, then click **Stop Recording**.
3. Download the recording from the list on the page.

- A recording is large, about 2 GB a minute at 1280x800 and 30 pairs a second, and about a quarter of that at 640x400. Use an M.2 drive if you can, and delete old recordings.
- It contains images of everything the cameras saw, people included. Think about that before sharing it.
- **"Pairs were left out"** means that the device could not save the images fast enough. Lower the frame rate or the resolution.

How to replay a recording is described in [vio-jni/README.md](https://github.com/That-OTTER-Nav/That-OTTER-Nav/blob/main/vio-jni/README.md#recording-on-the-robot).
