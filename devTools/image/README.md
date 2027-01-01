# Orange Pi 5 image (Phase 2 step 1)

The target board is the **Orange Pi 5** (RK3588S; microSD and M.2 NVMe, no eMMC, no onboard Wi-Fi
or Bluetooth). The tooling was first built and checked against the Orange Pi 5B image; it now starts
from PhotonVision's Orange Pi 5 image, and the findings below that come from the 5B image are
marked as such: rerun `verify-image.sh` on the Orange Pi 5 base to confirm them.

Builds That OTTER Nav's Orange Pi 5 image from PhotonVision's released one, checks it, and
smoketests it under QEMU. Everything runs in Docker, from Git Bash or WSL with Docker Desktop, or on
Linux. No board needed.

```bash
# 1. The base image: PhotonVision's Orange Pi 5 release, from
#    https://github.com/PhotonVision/photon-image-modifier/releases (v2026.1.3: photonvision_opi5.img.xz)
# 2. The fork's arm64 jar, with the web UI built on the host first (the container has no Node):
./gradlew photon-server:buildAndCopyUI
devTools/testing/linux/run.sh arm64 smoketest          # leaves build/linux-tests/arm64/that-otter-nav-*-linuxarm64.jar
# 3. Build, verify and smoketest the image:
devTools/image/build-image.sh build/os-images/photonvision_opi5.img.xz   # -> build/os-images/that-otter-nav_opi5.img.xz
devTools/image/smoketest.sh build/os-images/that-otter-nav_opi5.img.xz
```

Flash the result with Raspberry Pi Imager or `dd`. Then open http://thatotternav.local:5800, or log in with
`ssh otter@thatotternav.local` and the password `splish-splash`.

| Script | Does |
|---|---|
| `build-image.sh` | Copies the base image, loop-mounts its root filesystem in a privileged container, runs `set-identity.sh` and `customize-opi5.sh`, then `verify-image.sh` (before and after, so the log shows what changed), and compresses the result. Writes `verify-opi5.txt` beside the image |
| `customize-opi5.sh` | File changes only (no chroot, no emulation): the fork's jar and `image-version.json`, radios off |
| `set-identity.sh` | Hostname (also in saved settings that come with an image), login and the otter banner (`issue.txt`), without running anything of the image's. The other boards' images in `build.yml` use it too |
| `verify-image.sh` | PASS/FAIL checks: board, service, hostname, login, banner, radios |
| `smoketest.sh` | Imports the image's root filesystem as an arm64 container and, under QEMU, runs the image's own Java with `--smoketest --platform=LINUX_RK3588_64` (as upstream CI's `photon-image-runner` does) and asks the image's own `modprobe` what loading each radio driver would do. Fails if any radio module would load or PhotonVision can't read the image metadata |

| `test-boards.sh` | Tests the program on the images of all the boards in `boards.txt`: see below |

## Testing all boards

`test-boards.sh` takes PhotonVision's base images, installs our program on each as `build.yml` does,
and checks it under ARM emulation, with each board's own system and processor type: the first start's
names and logins, SSH, the self-test, the program started with the image's own service command, the
web page, and VIO on a recording. Needs Docker with arm64 emulation, on Linux or WSL. It takes about
4 minutes per board, three at a time, and only reads the base images.

```bash
# In a folder of their own: the images named in boards.txt, from the release that build.yml names
DATASET=<a recording in the EuRoC layout, about 12 s> \
    devTools/image/test-boards.sh <folder> that-otter-nav-<version>-linuxarm64.jar [board...]
```

It does not cover what needs the board itself: the kernel and its start-up, cameras, GPU, NPU, lights,
and speed. Images from elsewhere still have logins of their own: `pi` on Raspberry Pi OS, and
`orangepi` and `root` on the Orange Pi 6 Plus.

## What the base image is (measured on the 5B image)

PhotonVision v2026.1.3's `photonvision_opi5b.img.xz` (624 MB) is Ubuntu 24.04.1 for Rockchip
(Joshua-Riek/ubuntu-rockchip v2.4.0) with kernel 6.1.0-1025-rockchip, modified by
`photon-image-modifier/install_opi5.sh`:

- **Board:** U-Boot picks `rk3588s-orangepi-5b.dtb` from the kernel's device-tree directory, so the
  image is specific to the 5B; the Orange Pi 5 image should pick `rk3588s-orangepi-5.dtb`, which
  `verify-image.sh` now checks. GPT with a 4 MB firmware partition and a 2.7 GB root partition.
- **Storage:** the 5B has onboard eMMC; the Orange Pi 5 has none, and boots from microSD or an M.2
  NVMe drive. The image includes `ubuntu-rockchip-install`, which copies the running system to
  another drive (on the Orange Pi 5, NVMe). Booting from NVMe is a hardware check (step 4).
- **Wi-Fi/Bluetooth:** the Orange Pi 5 has no onboard radio, but an M.2 or USB adapter can add one,
  so the radio blocking stays. The 5B's AP6275P module uses the Rockchip vendor driver **`bcmdhd`** on this
  kernel, and Bluetooth goes over UART (`hci_uart`, `btbcm`). The base image only masks the
  Bluetooth setup service: under emulation its `modprobe` would load `bcmdhd` and the Bluetooth
  stack, `wpa_supplicant` is enabled, and rfkill starts radios unblocked.
  PhotonVision's newer Armbian-based script blacklists `brcmfmac` but not `bcmdhd`.
- **PhotonVision:** `photonvision.service` runs the jar on all cores: a drop-in lifts the base
  image's `AllowedCPUs=4-7`. The image's `compute.json` keeps VIO on the A76 cores and its background
  work on the A55s. Importing settings leaves that file alone.

## Radios off

FRC rules forbid wireless on the robot. `customize-opi5.sh`:

1. Refuses every Wi-Fi and Bluetooth driver the board family can load (`bcmdhd`, `brcmfmac`,
   Realtek, MediaTek, Intel, the Bluetooth stack) with `blacklist` plus `install <module> /bin/false`
   in `/etc/modprobe.d/photonvision-vio-no-radio.conf`. A plain blacklist still allows explicit and
   dependency loads.
2. Adds `modprobe.blacklist=...` to the kernel command line, in `extlinux.conf` (this boot) and
   `/etc/kernel/cmdline` (kept by `u-boot-update` on kernel upgrades). This also covers the
   initramfs.
3. Starts any radio that still appears soft-blocked (`rfkill default_state=0`).
4. Masks `wpa_supplicant`, `bluetooth` and `ap6275p-bluetooth`, and tells NetworkManager to leave
   Wi-Fi devices alone.

Under emulation (5B image), the image's `modprobe -n -v bcmdhd` answers `install /bin/false`. On the
board, check that `ip link` shows no `wlan0` and `rfkill list` is empty (step 4).

## Not included

- **Offline docs.** Upstream's release jar also carries the documentation website (`web/docs`,
  47 MB, built with Sphinx in their CI). The fork's jar has the UI but not the offline docs.
- **Building the OS from scratch.** The fork starts from PhotonVision's image instead of re-running
  `photon-image-modifier` on the Ubuntu base. That keeps upstream's tested OS and limits the fork's
  changes to the list above. If the base changes (PhotonVision's current images use Armbian), rerun
  `verify-image.sh` on the new base; it shows which checks need new handling.
