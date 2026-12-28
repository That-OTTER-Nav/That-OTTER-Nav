# Fork base

That OTTER Nav (this repository, photonvision-vio) is a **hard fork** of [PhotonVision](https://github.com/PhotonVision/photonvision). It does not track upstream: there is no `upstream` remote, and upstream changes are brought in only by deliberate cherry-pick.

| | |
|---|---|
| Upstream repository | https://github.com/PhotonVision/photonvision |
| Base release tag | `v2026.3.4` (latest stable release at fork time; `v2027.0.0-alpha-2` was the newest prerelease) |
| Base commit | `a5be3d062ce5c145f4a759b0207057f218cda6b3` (2026-04-10) |
| Forked on | 2026-12-21 |
| License | GPL-3.0, inherited (see [LICENSE](LICENSE)) |

Upstream history up to the base commit is kept in this repository, so `git log`, `git blame` and hash-based cherry-picks work.

## Bringing in an upstream change

```bash
git fetch https://github.com/PhotonVision/photonvision.git <branch-or-tag>
git cherry-pick -x <commit>
```

`-x` records the upstream hash in the commit message. Add each picked commit to the table below.

## Fork-specific changes to upstream files

| Area | Change |
|---|---|
| `.github/workflows/*` | Steps that publish to PhotonVision's infrastructure (docs and website rsync, demo, PyPI) are guarded with `github.repository == 'PhotonVision/photonvision'`, matching upstream's own release job. Docker builds use `$GITHUB_WORKSPACE` instead of a hardcoded `/__w/photonvision/photonvision`. |
| `README.md` | Introduces That OTTER Nav and credits PhotonVision; upstream's introduction, badge and invitations are removed. |
| `photon-client`: logos, favicon, page title, `plugins/vuetify.ts` (colors), `photon-sidebar.vue`, `AboutDialog.vue` (new), and the name in messages | **Rebrand to That OTTER Nav.** Names that robot code, devices or updates depend on stay: packages, PhotonLib, NetworkTables, hostname, release files. `docs/` and `website/` are upstream's and unchanged. |
| `photon-server/.../Main.java`, `RequestHandler.java` | The new name in the start-up line and the update message. |
| `build.gradle` | The base tag pins development snapshots that PhotonVision has since deleted from maven.photonvision.org, so the tag no longer builds. These now point at the nearest releases: `rknnVersion` `dev-v2026.0.1-1-g89b2888` → `v2026.0.1`, `rubikVersion` `dev-v2026.0.1-4-g13d6279` → `v2026.0.1`, `mrcalVersion` `dev-v2026.0.0-1-g239d80e` → `v2026.0.0`. Spotless also excludes `**/.venv/**`, so a local Python venv (e.g. `photon-lib/py/.venv` for pytest) isn't format-checked. |
| `shared/common.gradle` | Test task: the `photonvision.updateGolden` system property (set by `-PupdateGolden`), `test-resources/golden/` declared as a test input, and the test task never up to date in update mode. Used by the golden-output tests. |
| `photon-client/pnpm-workspace.yaml` | Added, copied from upstream `main`. It lets the build scripts of `@parcel/watcher`, `core-js` and `vue-demi` run. Without it, current pnpm 10.x stops with `ERR_PNPM_IGNORED_BUILDS`. |
| `photon-core/.../objects/RubikObjectDetector.java` | `RubikJNI.create` called with only the model path, matching rubik_jni `v2026.0.1`. The model-version argument from upstream #2325 is dropped. This affects only the Rubik Pi NPU, which this fork doesn't target. |
| `photon-targeting/.../estimation/RotTrlTransform3d.java` and `RotTrlTransform3d.h` | **Bug fix.** The two-pose constructor `RotTrlTransform3d(initial, last)` now computes R_last·R_initial⁻¹, so `apply(initial)` returns `last`. Upstream used `last − initial` (R_initial⁻¹·R_last), which is wrong unless the rotations commute (about 26° off in a general 3D case). Nothing in this repo calls it; it changes results only for external photon-lib users of that constructor. Python has no such constructor. Regression tests are in `EstimationGeometryTest` and `RotTrlTransform3dTest.cpp`. Worth offering upstream. |
| `shared/javacommon.gradle` | Test task: the same `photonvision.updateGolden` property and golden inputs as `shared/common.gradle`, for `photon-targeting` and `photon-lib` (packet fixtures, NT topic golden). |
| `photon-lib/py/test/openCVHelp_test.py` | **Test fix.** Rotation checks in the solvePnP tests compare angles modulo 2π (`_angle_diff`). Upstream compared raw angles, so `test_SolvePNP_SQUARE` failed whenever the solver returned −π for an expected +π. |
| `photon-core/.../hardware/metrics/SystemMonitor.java` | **Bug fix.** `logSystemInformation` skips the process details when OSHI's `getCurrentProcess()` returns null (it does when Windows performance counters can't be read). Upstream threw a `NullPointerException` from `Main`, so the backend didn't start on such machines. |
| `photon-core/.../pipeline/*PipelineSettings.java`, `NumberCouple.java` | **Bug fix.** `equals()`/`hashCode()` cover every persisted field: `CVPipelineSettings` skipped `cameraAutoExposure`, `cameraAutoWhiteBalance` and `blockForFrames`; Reflective, DriverMode, ObjectDetection and ArUco settings had no `equals()`; `NumberCouple` overrode `equals()` without `hashCode()`. No upstream code compares settings, so behavior is unchanged today. |
| `photon-targeting/src/test/java/jni/FileLoggerTest.java` | **Test fix.** Watches a temp file it writes instead of `/var/log/kern.log`, and checks the lines arrive. Where `kern.log` doesn't exist (CI containers, journald-only systems) upstream's test hung forever in `stop()`: `wpi::FileLogger`'s reader thread blocks on an inotify descriptor with no watch, and its destructor joins that thread. Now has a 30 s timeout. |
| `photon-targeting/src/main/native/jni/FileLoggerExtrasJNI.cpp` | **Bug fix.** `getNewLines` passed a non-null-terminated `std::vector<char>::data()` to `NewStringUTF`, reading past the buffer. Now copies into a `std::string` first. |
| `photon-core/.../pipe/impl/GrayscalePipe.java`, `HSVPipe.java`, `ResizeImagePipe.java`, `RotateImagePipe.java`, `vision/objects/Letterbox.java` | Resize, color conversion and rotation go through `ImageOps` (Phase 2 compute paths). The default CPU backend makes the same OpenCV calls; goldens unchanged. |
| `photon-core/.../processes/VisionRunner.java`, `photon-server/.../Main.java` | `VisionRunner` pins its thread per `compute.json`; `Main` loads that config after `ConfigManager`. No-ops without the file. |
| `photon-server/src/test/resources/web/index.html` | Test-only placeholder so `ServerApiTest` can start Javalin without a built UI. |
| `.github/workflows/opi5-image.yml` | New, manual only: builds, verifies and smoketests the Orange Pi 5 image (`devTools/image/`). |
| `.github/workflows/*.yml` | **Push triggers turned off for now** (Actions minutes in a private repo): each `push:` trigger is replaced by `workflow_dispatch:`, so workflows run from the Actions tab or on pull requests. Restore `push:` to turn them back on. |
| `.github/workflows/python.yml`, `dependency-submission.yml` | CI in a private fork: `python.yml` grants `contents: read` (checkout failed with only `id-token`); dependency submission runs only in `PhotonVision/photonvision`. `build.yml`'s macOS photonlib job runs on `macos-15` (macos-26's Xcode rejects a flag WPILib 2026 passes). |
| `.github/workflows/build.yml` | `build-gradle` job: coverage-gate self-test and gate (`devTools/testing/coverage_gate.py` against `coverage_baseline.json`), and the measured coverage uploaded as the `coverage-measured` artifact. New `test-linux-arm64-emulated` job: the Java, C++ and Python suites and the smoketest in an arm64 container under QEMU (`devTools/testing/linux/run.sh`). |
| `.github/workflows/lint-format.yml` | `client-lint-format` job: runs the Vitest unit tests (`pnpm run test-unit`). |
| `photon-client/package.json`, `pnpm-lock.yaml`, `tsconfig.config.json` | `vitest`, `@vue/test-utils`, `happy-dom` and `vue-tsc` dev dependencies and the `test-unit` and `type-check` scripts. The referenced TypeScript project may emit declarations, which `vue-tsc --noEmit` requires of it. |
| `photon-client/src/`: `common/pv-select.vue`, `common/pv-slider.vue`, `app/photon-calibration-visualizer.vue`, `cameras/CameraCalibrationCard.vue`, `settings/ApriltagControlCard.vue`, `dashboard/ConfigOptions.vue`, `dashboard/tabs/InputTab.vue`, `types/PipelineTypes.ts` | Fixes for upstream's 67 type errors, so that `pnpm run type-check` passes. `pv-select` is generic in its value's type, and the 3D calibration and driver mode settings have their own `pipelineType`. |
| `photon-client/src/components/app/photon-camera-stream.vue` | **Bug fix.** The retry after a stream error threw if the stream had been removed meanwhile. |
| `photon-server/.../RequestHandler.java`, `photon-core/.../processes/VisionModule.java` | **Bug fix.** Canceling a calibration before it has enough snapshots answers 200 instead of 500, and isn't logged as an error. |
| `photon-core/.../camera/FileVisionSource.java` | **Bug fix.** Starting a calibration on a file camera threw a `NullPointerException`, because its settings hid the base class's list of video modes. |

## Upstream commits cherry-picked since the fork

| Upstream hash | Summary | Date picked |
|---|---|---|
| — | — | — |
