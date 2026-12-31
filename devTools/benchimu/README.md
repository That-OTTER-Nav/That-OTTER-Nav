# benchimu: a robot's IMU without a robot

This computer stands in for the roboRIO: it runs the NetworkTables server and the time synchronization, and sends IMU readings to PhotonVision as robot code does with `PhotonVio`.

It needs Java 17 (WPILib brings it) and this fork's PhotonVision jar for this computer (`that-otter-nav-*-winx64.jar` on Windows), of the same version as on the device. Do not run it beside robot code or a robot simulation: they use the same ports. Windows may ask whether Java may use the network; allow it.

On the device, open **Settings** and enter this computer's address as the team number.

## With motion: a recording

The device plays a recording's images as its cameras, and this computer sends the readings its IMU made at the same moments. Use this to measure speed: VIO works hardest when the cameras move. The recording has to be on both computers, in the EuRoC layout.

Copy the recording to the device, for example with `scp -r V1_01_easy otter@thatotternav.local:`. Then, on the device:

```
sudo systemctl stop photonvision
mkdir -p ~/bench && cd ~/bench
sudo taskset -c 4-7 java -jar /opt/photonvision/photonvision.jar --test-mode --vio-dataset ~/V1_01_easy --vio-imu-from-network
```

`taskset` gives it the same four fast cores as the service. The separate folder keeps the settings of the real cameras apart. `sudo systemctl start photonvision` goes back to normal.

On this computer:

```
java -cp that-otter-nav-winx64.jar BenchImu.java recording V1_01_easy
```

On the **VIO** page, set the mode to **Cameras and IMU** and switch on **Estimate the robot's position**. **Compute time** there is the time spent on each pair of images.

Without `--vio-imu-from-network` the device plays the IMU as well, and no second computer is needed. The work is the same but for receiving the readings.

The images come from files, so this does not measure the cameras: capturing, and how far apart in time their images are.

## Without motion: a still IMU

For real cameras that stand still. The readings are gravity and a little noise:

```
java -cp that-otter-nav-winx64.jar BenchImu.java still --up z
```

`--up` is the IMU's axis that points up, as the VIO page's mount says. Do not move the cameras: the IMU would contradict them. It checks the connection, the clocks and a long run's temperature. It makes VIO look faster than it is.

## What it shows

Once a coprocessor has VIO on, every two seconds: whether PhotonVision is connected, how many readings were sent, what VIO is doing and how many poses came back.

Checked with EuRoC V1_01, this program on Linux and PhotonVision on Windows, over a virtual network and with unrelated clocks: all readings arrived, in step with the images to 0.005 ms, and VIO gave a pose for every pair. The arm64 build also works with it, under emulation. Not yet checked on an Orange Pi 5 or over a real network.
