<p align="center">
  <img src="docs/source/_static/assets/that-otter-nav.svg" alt="That OTTER Nav" width="640" />
</p>

# That OTTER Nav

> [!IMPORTANT]
> **About the first release, `2026-R303`:** we published it to comply with FRC rule [R303](https://frctools.com/2026/rule/R303), which allows robot software written before Kickoff only if its source is public before Kickoff. It has been tested and benchmarked on an Orange Pi 5, but **not on a robot yet**. Try it on yours before you rely on it.

**O**ptical **T**racking and **T**ag-based **E**stimation for **R**eal-time Nav: a robot's position on the field from two cameras, an IMU and AprilTags, for the *FIRST* Robotics Competition. It runs on a coprocessor such as the Orange Pi 5, and you set it up in a web browser.

It is built on [PhotonVision](https://photonvision.org) `v2026.3.4` and does what PhotonVision does. This page shows what is different. It is a separate project, not affiliated with or endorsed by PhotonVision, so please report problems in [our issues](https://github.com/That-OTTER-Nav/That-OTTER-Nav/issues) and not to their team.

**Start here:** [install it](docs/source/docs/quick-start/quick-install.md) · [set up the odometry](docs/source/docs/vio/index.md) · [add PhotonLib to robot code](docs/source/docs/programming/photonlib/adding-vendordep.md) · [all documentation](docs/source/index.md)

## Compared With PhotonVision

In our tests, against PhotonVision's default settings:

- **24 % more AprilTag views found** on a recording with real tags, or 48 % more with NAPA's fine search. With tags drawn into images it found 10 % fewer.
- **53x faster at finding tags:** 0.20 ms per image instead of 10.69 ms, on one desktop core.
- **88 % smaller position error** in simulated matches: 1.9 cm with our visual-inertial odometry, against 15.5 cm for the usual mix of the same tags, wheels and gyro.

| | PhotonVision v2026.3.4 | That OTTER Nav |
|---|---|---|
| **AprilTag detector** | AprilTag 3 or ArUco | [NAPA](https://github.com/zwatx/NAPA) by default; the others can still be chosen |
| **Tag corners** | Each half a pixel too far right and down | Corrected, which moves poses by up to 4 mm in our test images |
| **Robot position with no tag in view** | From the wheels and gyro, in robot code | Tracked by [visual-inertial odometry](#visual-inertial-odometry) |
| **Object detection** | On the RK3588, QCS6490 and similar NPUs | The same models, speed and accuracy. We changed nothing here |
| **Calibrating one camera** | Yes | Yes, the same |
| **Calibrating a stereo pair** | No | Yes: also refines both lenses, drops bad snapshots, and shows which parts of the image are still missing. With one camera turned 0.8° sideways, calibrating cut the VIO error [by over 80 %](devTools/bench/BENCHMARKS.md#what-the-calibrations-are-worth), from 40 cm or more to 8 cm. An up-down tilt that small, VIO corrects by itself |
| **Calibrating cameras with an IMU** | No | Yes, from one recording: position, angle and time offset. With an IMU 1.7° off square, calibrating cut the VIO error [by 46 %](devTools/bench/BENCHMARKS.md#what-the-calibrations-are-worth), from 14 cm to 8 cm |
| **Reading a camera** | In the pipeline's own loop | On its own thread, so a slow pipeline doesn't hold up the next image |
| **Orange Pi 5 image** | Runs on the four fast cores | Uses all eight, with the odometry kept on the fast ones; Wi-Fi and Bluetooth drivers blocked |
| **Robot code** | PhotonLib | The same PhotonLib, with `PhotonVio` added |
| **Address and login** | `photonvision.local`, `photon` / `vision` | `thatotternav.local`, `otter` / `splish-splash` |

[FORK_BASE.md](FORK_BASE.md) lists every change to PhotonVision's files, including several bug fixes.

The accuracy and speed figures on this page come from recordings and simulated matches, processed on a desktop. VIO's results on recordings were measured with commit [`1c9de474`](https://github.com/That-OTTER-Nav/That-OTTER-Nav/commit/1c9de474) (2026-12-31), those in simulated matches with [`cde8896f`](https://github.com/That-OTTER-Nav/That-OTTER-Nav/commit/cde8896f) (2026-12-31). Tag detection doesn't depend on VIO.

### Finding AprilTags

NAPA compared with PhotonVision's default detector, on a public recording with real tags ([PennCOSYVIO](devTools/bench/BENCHMARKS.md)):

| | PhotonVision's default | NAPA | Difference |
|---|---:|---:|---:|
| Tag views found | 60.4 % | **75.1 %** | **24 % more** |
| Tag views found, NAPA's fine search | 60.4 % | **89.6 %** | **48 % more** |
| Error in the length of a tag's edge | 6.8 mm | **4.9 mm** | **28 % smaller** |
| Time per image, on one desktop core | 10.69 ms | **0.20 ms** | **53x faster** |

NAPA is not better at everything. On another recording with tags drawn into the images it found 10 % fewer (17,038 against 19,011), with 32 % smaller corner errors (0.086 px against 0.127 px). It also has no settings for decimation, blur or threads. [Choosing a detector](docs/source/docs/apriltag-pipelines/2D-tracking-tuning.md#detector) explains when to switch.

### Finding the Robot on the Field

101 simulated matches, ten of them with hard collisions. With PhotonVision, robot code usually joins the tags with the wheels and gyro. Both rows use the same tags, found by PhotonVision's detector, so the difference is VIO:

| Position from | Median error | 1 run in 10 is worse than | Median, hard collisions |
|---|---:|---:|---:|
| Gyro, tags and wheels | 15.5 cm | 63.7 cm | 22.4 cm |
| Gyro, tags and VIO | **1.9 cm** | **4.4 cm** | **3.9 cm** |
| Difference | **88 % smaller** | **93 % smaller** | **83 % smaller** |

## Visual-Inertial Odometry

VIO works out how the robot moves by watching the scene with two cameras, side by side. An IMU carries the estimate from one image to the next, and AprilTags place it on the field. Wheel slip doesn't affect it.

- It runs with cameras only, cameras and IMU, or either one with AprilTags.
- It can use the robot's own IMU: robot code sends the readings with `PhotonVio`. An IMU wired to the coprocessor works too.
- In Java, C++ and Python, `PhotonVio` gives robot code the pose, its exact time and its uncertainty, ready for a WPILib pose estimator, and takes a starting pose.
- It recognizes places it has seen before, which removes drift even without tags.
- While driving, it corrects small errors between the two cameras.
- As an option, the XFeat neural network runs on the RK3588's NPU to find lost features again.
- You can record a match on the robot, and replay it on a computer with other settings.

You need two global-shutter cameras with the same resolution that take their images close together in time, a coprocessor of about the Orange Pi 5's speed, and preferably an IMU with raw gyro and accelerometer readings. [Setting Up VIO](docs/source/docs/vio/setup.md) has the details.

### How Accurate It Is

| Test | Error | For comparison |
|---|---:|---|
| Simulated matches without tags, 112 runs (median) | 3.7 cm | Never lost track. Cameras only, without refining the stereo calibration: 10.0 cm, lost in 9 |
| Drone, 8 flights ([EuRoC](devTools/bench/BENCHMARKS.md)) | 4.8 cm | ORB-SLAM3 3.9 cm, BASALT 5.8 cm |
| Hand-held in one room (TUM-VI) | 2.0 cm | ORB-SLAM3 1.0 cm, BASALT 8.2 cm |
| 150 m walks, with AprilTags (PennCOSYVIO) | 10.6 cm | Without tags: 47 cm |

The three recordings were run without the two corrections that are on by default. With them: 6.0, 1.9 and 7.7 cm.

ORB-SLAM3 is a leading research system, and more accurate on the drone and hand-held recordings. It is made for a stronger computer, though: its authors recommend [one like an i7](https://github.com/UZ-SLAMLab/ORB_SLAM3#2-prerequisites), while ours is made for the Orange Pi 5's processor. On 112 simulated matches, with its settings for drones, it lost track in 31, and ours in 1 (an earlier round, of 2026-12-25). Neither needs a GPU.

Without tags, errors grow with distance, and darkness together with violent motion is the weak spot. [All results](devTools/bench/BENCHMARKS.md), including those that went badly, are in the repository, and the simulated matches are [on Hugging Face](https://huggingface.co/datasets/jnemecek/FRC-VIO-sim).

## Building

You need **JDK 17** (on Windows, the one that comes with WPILib), **Node.js 22** or later and **pnpm**. The [build instructions](docs/source/docs/contributing/building-photon.md) go into more detail.

```bash
git clone https://github.com/That-OTTER-Nav/That-OTTER-Nav
cd That-OTTER-Nav
./gradlew run          # build it and start it; then open http://localhost:5800
```

On Windows' Command Prompt, write `gradlew` instead of `./gradlew`.

| To | Run |
|---|---|
| Build the program, into `photon-server/build/libs` | `./gradlew shadowJar` |
| Build it for a coprocessor | `./gradlew installArm64Toolchain` once, then `./gradlew shadowJar -PArchOverride=linuxarm64` |
| Copy it to a coprocessor and start it | `./gradlew deploy -PArchOverride=linuxarm64` |
| Run the tests | `./gradlew test`, and `pnpm run test-unit` in `photon-client` |
| Fix the formatting before a pull request | `./gradlew spotlessApply`, and `pnpm run format` in `photon-client` |
| Try PhotonLib in a robot project on this computer | `./gradlew publishToMavenLocal` |
| Build the Orange Pi 5 image | See [devTools/image](devTools/image/README.md) |

The [Java](photonlib-java-examples), [C++](photonlib-cpp-examples) and [Python](photonlib-python-examples) examples are complete robot projects, some with simulation. [Running them](docs/source/docs/contributing/building-photon.md#running-examples) takes one command each.

### Gradle Arguments

They are case sensitive.

| Argument | Does |
|---|---|
| `-PArchOverride=<platform>` | Builds for another platform: `winx64`, `winarm64`, `macx64`, `macarm64`, `linuxx64`, `linuxarm64` or `linuxathena` (the roboRIO) |
| `-PtgtIP=<address>` | Where `deploy` copies the program (`thatotternav.local`) |
| `-PtgtUser=<name>`, `-PtgtPw=<password>` | The login `deploy` uses (`otter`, `splish-splash`). For a device set up with PhotonVision's image, use `photon` and `vision` |
| `-Pprofile` | Turns on JVM profiling |
| `-PwithSanitizers` | On Linux, builds with `-fsanitize=address,undefined,leak` |
| `-PenableTestUi` | Lets tests open windows |
| `-PupdateGolden` | Rewrites the tests' expected results instead of comparing with them |
| `-PnoGtsam` | Builds without GTSAM, even if it is there |

Building for another platform needs WPILib's toolchain: `./gradlew installArm64Toolchain` or `./gradlew installRoboRioToolchain`.

### Out-of-Source Dependencies

These parts are built from other repositories. Gradle downloads the finished libraries from PhotonVision's Maven server.

| Repository | What it is |
|---|---|
| [photon-image-modifier](https://github.com/PhotonVision/photon-image-modifier) | The system images ours are made from |
| [photon-libcamera-gl-driver](https://github.com/PhotonVision/photon-libcamera-gl-driver) | Driver for Raspberry Pi CSI cameras |
| [mrcal-java](https://github.com/PhotonVision/mrcal-java) | Camera calibration with [mrcal](https://mrcal.secretsauce.net/) |
| [rknn_jni](https://github.com/PhotonVision/rknn_jni) | Object detection on Rockchip NPUs |
| [rubik_jni](https://github.com/PhotonVision/rubik_jni) | Object detection on the Rubik Pi 3's NPU |
| [GTSAM](https://github.com/borglab/gtsam) 4.3.0 | Not in our releases. Only for experiments with bundle adjustment, which made the odometry [slower and less accurate](devTools/bench/ABLATION.md). [build_gtsam.sh](vio-core/third_party/build_gtsam.sh) builds it |

NAPA and RCDL are in this repository, under [vio-core/third_party](vio-core/third_party).

## Contributors

Pull requests are welcome; the [guidelines](docs/source/docs/contributing/guidelines.md) say what to expect. [Publishing and Releasing](docs/source/docs/contributing/developer-docs/releasing.md) is for maintainers.

### Teams

These teams have contributed to That OTTER Nav:

<p>
  <img src="team-logos/frc_4967.png" alt="FRC Team 4967" title="FRC Team 4967" height="100" />
</p>

To add your team, see [Adding Your Team's Logo](docs/source/docs/contributing/guidelines.md#adding-your-teams-logo).

## Acknowledgments

That OTTER Nav exists because of **[PhotonVision](https://github.com/PhotonVision/photonvision)** and its [contributors](https://github.com/PhotonVision/photonvision/graphs/contributors). The cameras, pipelines, single-camera calibration, web interface and PhotonLib are their work. PhotonVision was itself forked from [Chameleon Vision](https://github.com/Chameleon-Vision/chameleon-vision/).

**[NAPA](https://github.com/zwatx/NAPA)**, by **Zachary Wilson**, finds the AprilTags.

The odometry is built with:

- [Stereo_VO](https://github.com/Tim-HW/Stereo_VO) by Timothée Fréville, whose stereo odometry ours started from
- [XFeat](https://github.com/verlab/accelerated_features) by Potje et al., the optional neural features
- [RCDL](https://github.com/ruisv/rcdl), which runs XFeat on the NPU
- [AprilTag](https://github.com/AprilRobotics/apriltag), [WPILib](https://github.com/wpilibsuite/allwpilib) and [its build of OpenCV](https://github.com/wpilibsuite/thirdparty-opencv)

It was measured with the [EuRoC](https://projects.asl.ethz.ch/datasets/doku.php?id=kmavvisualinertialdatasets), [TUM-VI](https://cvg.cit.tum.de/data/datasets/visual-inertial-dataset), [PennCOSYVIO](https://daniilidis-group.github.io/penncosyvio/), [VECtor](https://star-datasets.github.io/vector/) and [KITTI](https://www.cvlibs.net/datasets/kitti/) recordings, against [ORB-SLAM3](https://github.com/UZ-SLAMLab/ORB_SLAM3), [BASALT](https://gitlab.com/VladyslavUsenko/basalt) and [OpenVINS](https://github.com/rpng/open_vins). The simulated matches follow paths that FRC teams published in their robot logs; [their credits](devTools/sim/huggingface/CARD.md) are with the data set.

PhotonVision, and so That OTTER Nav, also uses [mrcal](https://mrcal.secretsauce.net/), [Apache Commons](https://commons.apache.org/), [diozero](https://www.diozero.com/), [EJML](https://github.com/lessthanoptimal/ejml), [Javalin](https://javalin.io/), [JSON](https://json.org), [Jackson](https://github.com/FasterXML/jackson), [MessagePack for Java](https://github.com/msgpack/msgpack-java), [OSHI](https://github.com/oshi/oshi), [QuickBuffers](https://github.com/HebiRobotics/QuickBuffers), [SQLite JDBC](https://github.com/xerial/sqlite-jdbc) and [ZT ZIP](https://github.com/zeroturnaround/zt-zip).

## License

[GNU General Public License v3](LICENSE), like PhotonVision. The licenses of the code we use are in [ExternalLicenses](ExternalLicenses), and [THIRD_PARTY_NOTICES.md](ExternalLicenses/THIRD_PARTY_NOTICES.md) lists what the odometry added.
