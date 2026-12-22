# Orange Pi 5B image (Phase 2 step 1)

Builds photonvision-vio's Orange Pi 5B image from PhotonVision's released one, checks it, and
smoketests it under QEMU. Everything runs in Docker, from Git Bash or WSL with Docker Desktop, or on
Linux. No board needed.

```bash
# 1. The base image: PhotonVision's Orange Pi 5B release (624 MB), from
#    https://github.com/PhotonVision/photon-image-modifier/releases (v2026.1.3: photonvision_opi5b.img.xz)
# 2. The fork's arm64 jar, with the web UI built on the host first (the container has no Node):
./gradlew photon-server:buildAndCopyUI
devTools/testing/linux/run.sh arm64 smoketest          # leaves build/linux-tests/arm64/photonvision-*-linuxarm64.jar
# 3. Build, verify and smoketest the image:
devTools/image/build-image.sh build/os-images/photonvision_opi5b.img.xz   # -> build/os-images/photonvision-vio_opi5b.img.xz
devTools/image/smoketest.sh build/os-images/photonvision-vio_opi5b.img.xz
```

Flash the result like any PhotonVision Orange Pi image (balenaEtcher, Raspberry Pi Imager, `dd`).

| Script | Does |
|---|---|
| `build-image.sh` | Copies the base image, loop-mounts its root filesystem in a privileged container, runs `customize-opi5b.sh`, then `verify-image.sh` (before and after, so the log shows what changed), and compresses the result. Writes `verify-opi5b.txt` beside the image |
| `customize-opi5b.sh` | File changes only (no chroot, no emulation): the fork's jar and `image-version.json`, radios off |
| `verify-image.sh` | 25 PASS/FAIL checks: board, PhotonVision service, radios |
| `smoketest.sh` | Imports the image's root filesystem as an arm64 container and, under QEMU, runs the image's own Java with `--smoketest --platform=LINUX_RK3588_64` (as upstream CI's `photon-image-runner` does) and asks the image's own `modprobe` what loading each radio driver would do. Fails if any radio module would load or PhotonVision can't read the image metadata |

## What the base image is

PhotonVision v2026.1.3's `photonvision_opi5b.img.xz` is Ubuntu 24.04.1 for Rockchip
(Joshua-Riek/ubuntu-rockchip v2.4.0) with kernel 6.1.0-1025-rockchip, modified by
`photon-image-modifier/install_opi5.sh`:

- **Board:** U-Boot picks `rk3588s-orangepi-5b.dtb` from the kernel's device-tree directory, so the
  image is specific to the 5B. GPT with a 4 MB firmware partition and a 2.7 GB root partition.
- **eMMC:** the 5B has onboard eMMC. The image boots from microSD and includes
  `ubuntu-rockchip-install`, which copies the running system to eMMC
  (`sudo ubuntu-rockchip-install /dev/mmcblk0`). Booting from eMMC is a hardware check (step 4).
- **Wi-Fi/Bluetooth:** the 5B's AP6275P module uses the Rockchip vendor driver **`bcmdhd`** on this
  kernel, and Bluetooth goes over UART (`hci_uart`, `btbcm`). The base image only masks the
  Bluetooth setup service: under emulation its `modprobe` would load `bcmdhd` and the Bluetooth
  stack, `wpa_supplicant` is enabled, and rfkill starts radios unblocked.
  PhotonVision's newer Armbian-based script blacklists `brcmfmac` but not `bcmdhd`.
- **PhotonVision:** `photonvision.service` runs the jar with `AllowedCPUs=4-7` (the A76 cores).
  `compute.json` selections are limited to those CPUs (a `"little"` selection is left unpinned with a
  warning); remove `AllowedCPUs` from the service to use the A55s.

## Radios off

FRC rules forbid wireless on the robot. `customize-opi5b.sh`:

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

Under emulation, the image's `modprobe -n -v bcmdhd` answers `install /bin/false`. On the board,
check that `ip link` shows no `wlan0` and `rfkill list` is empty (step 4).

## Not included

- **Offline docs.** Upstream's release jar also carries the documentation website (`web/docs`,
  47 MB, built with Sphinx in their CI). The fork's jar has the UI but not the offline docs.
- **Building the OS from scratch.** The fork starts from PhotonVision's image instead of re-running
  `photon-image-modifier` on the Ubuntu base. That keeps upstream's tested OS and limits the fork's
  changes to the list above. If the base changes (PhotonVision's current images use Armbian), rerun
  `verify-image.sh` on the new base; it shows which checks need new handling.
