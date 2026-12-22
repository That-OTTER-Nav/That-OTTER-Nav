# Linux and emulated arm64 test runs

PhotonVision runs on Linux, and the Orange Pi 5B is arm64. These scripts run the test suites in
Ubuntu 24.04 containers (the same release upstream CI uses), natively on x86-64 or under QEMU as
arm64. They work from WSL2 or Git Bash with Docker Desktop's WSL2 backend, or on any Linux host
with Docker.

```bash
devTools/testing/linux/run.sh amd64                       # java cpp python (default suites)
devTools/testing/linux/run.sh arm64 java cpp python smoketest
JAVA_TASKS="photon-core:test --tests '*Stereo*'" devTools/testing/linux/run.sh amd64 java
```

- The working tree (uncommitted changes included) is synced into a Docker volume, so Linux build
  outputs never mix with a Windows checkout's `build/` folders. CRLF line endings from a Windows
  checkout are converted back to LF in the copy.
- Gradle caches and build outputs persist per platform in the `photonvision-vio-work-<platform>`
  and `photonvision-vio-gradle-<platform>` volumes; delete them to start clean.
- Results land in `build/linux-tests/<platform>/`: `summary.txt`, one log per suite, JUnit XML in
  `test-results/`, and the coverage gate output for full Java runs.
- `smoketest` builds the shadow jar and runs `--smoketest`. On arm64 it passes
  `--platform=LINUX_RK3588_64` (override with `SMOKE_PLATFORM`), as upstream's Orange Pi image test
  does.
- arm64 under QEMU is functional only and much slower than native; never read timing from it.

CI runs the arm64 suites in the `test-linux-arm64-emulated` job of `.github/workflows/build.yml`.
The x86-64 Linux suites already run natively in the `build-gradle` job.

## arm64 golden files

Floating point rounds slightly differently on arm64 (fused multiply-add, different SIMD paths in
OpenCV and the AprilTag detector), so a few golden results differ from x86 by more than the tight
golden tolerances. Those cases have an arm64 variant beside the shared file
(`2024_Amp_85in.arm64.json` next to `2024_Amp_85in.json`), used only on arm64. QEMU emulates arm64
floating point exactly, so the variants match a real Orange Pi.

After regenerating goldens on x86 (`./gradlew photon-core:test -PupdateGolden`), regenerate the arm64
variants too:

```bash
JAVA_TASKS="photon-core:test --tests *golden* -PupdateGolden" devTools/testing/linux/run.sh arm64 java
```

On arm64, update mode never touches the shared files: it writes a variant only where the result
doesn't match the shared file within tolerance, and deletes variants that are no longer needed. The
results land in `build/linux-tests/arm64/golden/`; copy the `*.arm64.json` files (and any deletions)
into `test-resources/golden/` and review the diff.

## OS image smoketest

`image-smoketest.sh` runs the smoketest inside a PhotonVision OS image's own root filesystem (its
Java and libraries), like upstream CI's `photon-image-runner` step, without loop devices or a
privileged container:

```bash
# the image: https://github.com/PhotonVision/photon-image-modifier/releases (photonvision_opi5b.img.xz)
devTools/testing/linux/image-smoketest.sh build/os-images/photonvision_opi5b.img.xz
```

It extracts the root partition with 7-Zip, imports it as a `linux/arm64` Docker image (cached), and
runs the newest `photonvision-*-linuxarm64.jar` with `--smoketest --platform=LINUX_RK3588_64`.
