# Phase 2: Orange Pi 5 platform hardening (progress)

**Target board: Orange Pi 5** (RK3588S, as the 5B; microSD and M.2 NVMe, no eMMC, no onboard
Wi-Fi or Bluetooth). Step 1 was built and checked against the 5B image; the tooling now starts from
PhotonVision's Orange Pi 5 image, and the step 1 findings below are from the 5B image until
`verify-image.sh` is rerun on the Orange Pi 5 base.

See [PLAN.md](../../PLAN.md) Phase 2. Step 4 (the hardware check) is deferred until the board is
used.

| Step | Status |
|---|---|
| 1. Image build from PhotonVision's OPi5 tooling, board config, radio off | ✅ on the 5B image; retargeted to the Orange Pi 5, rerun the checks on its image. Booting it on the board is step 4 |
| 2. Compute paths: threading, core affinity, accelerators behind interfaces with CPU fallbacks | ✅ |
| 3. Synchronized dual-camera capture, one monotonic clock, replay with injected faults | ✅ (sync, replay and capture threads; virtual V4L2 not available, see below) |

Steps 2 and 3 pass on Windows, Linux x86-64 and emulated arm64 (`devTools/testing/linux/`).
| 4. Hardware check | deferred |

## Step 1: Orange Pi image (checked on the 5B image)

`devTools/image/` was built against PhotonVision's v2026.1.3 Orange Pi 5B release (it now starts from the Orange Pi 5 one),
verifies it (25 checks) and smoketests it under QEMU. Details in [devTools/image/README.md](../image/README.md).

| | Stock PhotonVision image | photonvision-vio image |
|---|---|---|
| Base | Ubuntu 24.04.1 for Rockchip, kernel 6.1.0-1025-rockchip | same |
| Board | `rk3588s-orangepi-5b.dtb`; boots from microSD, `ubuntu-rockchip-install` copies to eMMC | same |
| Jar | PhotonVision v2026.1.3 | the fork's arm64 jar (UI included, offline docs not) |
| Wi-Fi (AP6275P, `bcmdhd`) | **loads** | refused (modprobe config and kernel command line) |
| Bluetooth (`hci_uart`, `btbcm`) | **loads**; setup service masked | refused; services masked |
| `wpa_supplicant` | **enabled** | masked |
| rfkill default | unblocked | blocked |
| Smoketest as `LINUX_RK3588_64` under QEMU | passes | passes |

Finding: **the stock Orange Pi 5B image leaves Wi-Fi on.** Its install script masks only the
Bluetooth setup service, and PhotonVision's newer Armbian-based script blacklists `brcmfmac` but not
`bcmdhd`, the driver the 5B's AP6275P actually uses on the vendor kernel. FRC teams using the stock
image rely on the radio never being configured.

Found while building the image: the service's `AllowedCPUs=4-7` limits which CPUs PhotonVision may
use, so `compute.json` selections are now limited to the process's allowed CPUs. A selection
entirely outside them (`"little"` on the stock service) leaves the role unpinned with a warning,
instead of failing in `sched_setaffinity` at every thread start. (Since then the image lifts that
limit and comes with a `compute.json` of its own: see [the image's README](../image/README.md).)

## Step 2: compute paths

Package `org.photonvision.common.hardware.compute` (photon-core):

| Class | Role |
|---|---|
| `CpuTopology` | Finds big and LITTLE cores from sysfs (`cpu_capacity`, else `cpuinfo_max_freq`), split at the midpoint so binned clusters stay together. RK3588S: A55 = 0-3, A76 = 4-7. Uniform machines: every core is big |
| `ThreadAffinity` | Pins the calling thread. `LinuxThreadAffinity` calls glibc `sched_setaffinity` through JNA (already on the classpath via OSHI); elsewhere a no-op |
| `ComputeConfig` / `ComputeManager` | Optional `photonvision_config/compute.json`: per-role cores (`visionCores`, `vioCores`, `backgroundCores`: default / big / little / all / "4-7"), `opencvThreads`, `imageOps`. **Defaults change nothing**, so stock behavior is unchanged without the file |
| `ImageOps` / `CpuImageOps` | Resize, color conversion and rotation behind one interface. The CPU backend makes exactly upstream's OpenCV calls. `RGA` can be selected but falls back to the CPU with a warning until an RGA binding exists |

Wiring (upstream files, listed in `FORK_BASE.md`): `VisionRunner` pins its thread as `VISION` at
start; `Main` loads the config after `ConfigManager`; `GrayscalePipe`, `HSVPipe`,
`ResizeImagePipe`, `RotateImagePipe` and `Letterbox` call `ImageOps`. All pipeline goldens are
unchanged.

Example for the Orange Pi 5:

```json
{"visionCores": "big", "vioCores": "big", "backgroundCores": "little"}
```

Tests: `CpuSetTest`, `CpuTopologyTest` (fixture sysfs trees for RK3588S, binned clusters, Pi 5, x86,
none), `ComputeManagerTest`, `ImageOpsTest` (byte-identical to OpenCV), `LinuxThreadAffinityTest`
(pins a real thread on Linux; skipped on Windows).

Not done: the NPU has no CPU fallback (object detection needs an RKNN or Rubik device; a CPU path
such as OpenCV DNN is a separate decision). The Mali GPU isn't used by any pipeline yet.

## Step 3: stereo capture

Package `org.photonvision.vision.stereo` (photon-core). Capture timestamps already share one
clock: cscore stamps each frame with `wpi::Now` (monotonic), which `Frame.timestampNanos` carries.

| Class | Role |
|---|---|
| `StereoSynchronizer` | Pairs left/right frames within a tolerance, preferring the closest match; drops frames that can't pair, rejects out-of-order frames, caps queues when one camera stalls, releases dropped frames through a callback; skew and drop statistics |
| `StereoSyncConfig` | Tolerance from frame rate and trigger mode: 1 ms for a hardware trigger (the Phase 2 target), just under half a frame period for free-running cameras |
| `StereoCapture` | One capture thread per camera feeding the synchronizer; wraps PhotonVision `FrameProvider`s, so real cameras and replay share the path. Threads are pinned as `VISION` |
| `EurocStereoReplay` | Replays EuRoC-layout stereo datasets ([dataset format](../datasets/FORMAT.md)) |
| `TimingPerturbation` | Seeded faults for replay: per-frame jitter, constant right-camera skew, random drops |
| `ClockDomainMapper` | Maps a camera's own hardware clock onto the host clock (sliding-window minimum of arrival minus device time), for sensors that report their own timestamps |

Tests check that no emitted pair exceeds the tolerance and that every frame is paired or counted as
dropped, under: small jitter with a trigger (all 600 frames pair, RMS skew ≈ 212 µs as expected for
two 150 µs clocks), a 3 ms trigger fault (nothing pairs), free-running cameras 7 ms apart, 10%
drops (pairs ≈ N(1-p)²), and 8 ms jitter that reorders frames. `StereoCaptureTest` runs two real
threads.

**Virtual V4L2 (`v4l2loopback`)** isn't available: the WSL2 and Docker Desktop kernels don't ship
the module, and GitHub's runners can't load it either. Capture through V4L2 stays upstream's cscore
`UsbCamera` code; everything after the frame grab is tested through `StereoCapture`. Hardware
triggering is a camera and wiring feature: it is selected through `TriggerMode`, and checked on the
board in step 4.
