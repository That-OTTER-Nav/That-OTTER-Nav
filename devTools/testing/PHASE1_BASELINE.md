# Phase 1: test baseline and gap report

Measured on the fork base (`v2026.3.4` plus the Phase 0 build fixes, commit `59042065`), 2026-12-21, on Windows x86-64 with JDK 17.0.21 and MSVC 14.44.

To regenerate the coverage tables:

```bash
./gradlew test jacocoTestReport
python devTools/testing/coverage_summary.py --packages
```

---

## 1. What runs today

This table is the fork-base snapshot; later rows note what steps 1–8 changed.

| Suite | Where | Result locally | Run by CI |
|---|---|---|---|
| Java (JUnit 5), `photon-core` | 33 classes | 122 passed, 1 skipped (`HardwareTest`, needs a Pi) | yes |
| Java, `photon-lib` | 7 classes | 82 passed | yes |
| Java, `photon-targeting` | 15 classes | 21 passed, 1 skipped (`FileLoggerTest`) | yes |
| Java, `photon-server` | none at the fork base; 1 class now (step 7) | 7 passed | yes |
| C++ (GoogleTest), `photon-lib` | 6 files | passed | yes |
| C++ (GoogleTest), `photon-targeting` | 4 files | passed | yes |
| Frontend (Vitest) | none at the fork base; 3 files now (step 7) | 18 passed | yes (`lint-format.yml`, since step 7) |
| Python (pytest), `photonlibpy` | 6 files (7 after step 4) | run locally in a uv venv since step 4: 70 passed after one upstream test fix | yes (`python.yml`) |
| Frontend (Playwright) | 2 specs (`input.spec.ts`, `platformDependent/od.spec.ts`); `smoke.spec.ts` added in step 7 | run locally in Chromium since step 7 (see 3g) | yes (`build.yml`) |

Test data: `test-resources/` (133 MB), with images from the 2019–2026 games, AprilTag and polygon images, ChArUco and checkerboard calibration sets, RKNN/Rubik model files, hardware configs, and two old config folders for migration tests.

---

## 2. Java coverage baseline (JaCoCo)

| Module | Lines | Line % | Branch % | Method % | Classes |
|---|---|---|---|---|---|
| `photon-core` | 5374/9822 | 54.7% | 33.8% | 54.8% | 235/312 |
| `photon-lib` | 939/1480 | 63.4% | 51.1% | 59.6% | 13/14 |
| `photon-server` | no tests | 0% | 0% | 0% | — |
| `photon-targeting` | 789/3360 | 23.5% | 9.1% | 32.8% | 36/62 |
| **All measured** | 7102/14662 | **48.4%** | **27.3%** | 49.6% | 284/388 |

How to read these numbers:
- **Coverage is per module.** A module only gets credit for its own tests. For example, `photon-targeting`'s `org.photonvision.estimation` (OpenCV helpers, multi-tag PnP) shows **0%**, even though `photon-lib`'s pose-estimator and simulation tests call into it. The real coverage of that code is higher than shown, but nothing in `photon-targeting` tests it directly.
- **Generated code lowers `photon-targeting`.** `org.photonvision.proto` is 1,789 generated lines at 7.6%. Without it, the module is roughly 41% line coverage.
- **C++ and Python coverage are not measured.** There is no gcov/llvm-cov or pytest-cov setup.
- **Upstream's report locations vary.** `photon-core` and `photon-server` (via `shared/common.gradle`) write to `build/customJacocoReportDir/` and `build/jacocoHtml/`. The other modules use Gradle's default `build/reports/jacoco/`. The summary script reads both.

### Lowest-covered `photon-core` packages (by size)

| Package | Lines | Line % | What it is |
|---|---|---|---|
| `common.hardware.metrics` | 0/300 | 0% | CPU/GPU/temperature metrics (Pi-specific shell calls) |
| `vision.camera.csi` | 0/144 | 0% | libcamera CSI cameras (Pi only) |
| `vision.objects` | 13/176 | 7.4% | RKNN / Rubik object detectors (NPU only) |
| `common.networking` | 31/321 | 9.7% | Network/IP configuration |
| `vision.camera.USBCameras` | 63/424 | 14.9% | USB camera control (exposure, modes, quirks) |
| `common.dataflow.networktables` | 170/423 | 40.2% | **NT publishing of pipeline results** |
| `common.configuration` | 646/1261 | 51.2% | Settings storage and migration |
| `vision.processes` | 634/1127 | 56.3% | Vision module / pipeline management |

Full per-package tables are in the appendix.

---

## 3. Gap report against the Phase 1 plan

Status: ✅ covered well enough · 🟡 partial · ❌ missing. The text under each heading is the original gap report at the fork base; the headings show the status after steps 1–8.

### 3.1 Pipeline golden-output tests ✅ (done in steps 1 and 5, see 3a and 3e)

What exists checks results **loosely**: corner positions within ±10 px, translation within ±0.2 m, rotation axes within ±0.1. That catches a broken pipeline, but not a regression of a few pixels or centimeters, which is the scale that matters for VIO.

| Pipeline | Existing tests | Gap |
|---|---|---|
| AprilTag 36h11 | `AprilTagTest` (3): one tag facing the camera, one distorted, the 127-detection cap | ❌ no stored golden outputs; ❌ **multi-tag field pose** is not tested in `photon-core` at all (no MultiTarget/multitag references in core tests); no decision-margin, hamming or ambiguity checks |
| ArUco | `ArucoPipelineTest` (1): corners ±10 px | no pose assertion, a single image |
| Reflective | `ReflectivePipelineTest` (2): target count | no geometry assertions |
| Colored shape | `ShapeBenchmarkTest` (benchmark only) | ❌ no correctness assertions |
| Circle/PnP | `CirclePNPTest` (2), `SolvePNPTest` (3) | `SolvePNPTest` mostly checks matrix shapes |
| Object detection (RKNN/Rubik) | none in Java (frontend `od.spec.ts` is platform-dependent) | ❌ no x86 path: needs a mocked detector interface to test pre- and post-processing |

**Proposed:** a golden-output harness that runs every pipeline over a fixed image set from `test-resources/testimages` and compares against checked-in JSON: per-target corners, pose, ambiguity and area, plus the multi-tag result. Tolerances should be tight (around 0.5 px, 1 mm, 0.1°) and set per platform where OpenCV builds differ. A `-PupdateGolden` flag would regenerate the files on purpose.

### 3.2 Calibration ✅ (done in step 3, see 3c)

- `Calibrate3dPipeTest` (12) and `CalibrationRotationPipeTest` (11) exist. The main accuracy check is that the principal point lands within **10%** of the image center. There is no check of focal length, distortion or RMS reprojection error against a known result.
- ChArUco and checkerboard image sets are already in `test-resources`.
- **Proposed:** store reference intrinsics, distortion and RMS for each calibration set (both OpenCV and mrcal), and assert tight tolerances. This matters for VIO: Phase 3 builds on calibration, and Phase 8 compares VIO-assisted calibration against this baseline.

### 3.3 NetworkTables and packet contract ✅ (done in step 4, see 3d)

- ✅ Packet round trips exist per language: Java `PacketTest` and the per-type serde and proto tests in `photon-targeting`, C++ `PacketTest.cpp`, Python `photonCamera_test.py`.
- ❌ **No cross-language fixture:** no test decodes bytes produced by another language. A shared set of fixed byte files encoded in Java and decoded in C++ and Python (and the reverse) would catch serde drift.
- ❌ **No topic-name or schema contract test** for what `photon-core` publishes (`common.dataflow.networktables` 40%, `photon-targeting` `common.networktables` 0%). Renaming a topic would not fail any test today.
- ✅ `TimeSyncTest` exists in Java and C++. This matters later, because IMU timestamps will depend on it.

### 3.4 Settings persistence and migration ✅ (round trip for all types added in step 6, see 3f)

- `SQLConfigTest` (5) loads and migrates the `v2024.3.1` and `2025.3.1` config folders. `ConfigTest`, `NetworkConfigTest`, `HardwareConfigTest` and `PathManagerTest` cover load and save.
- Gap: no round-trip test of **every** pipeline-settings type (save, reload, deep-equal). This matters because a Stereo VIO pipeline type will be added in Phase 6.

### 3.5 Frontend ✅ (done in step 7, see 3g)

- Two Playwright specs exist and CI runs them. No component or unit tests (Vitest is not set up).
- **Proposed:** add Vitest for stores and settings serialization, plus Playwright smoke tests for the dashboard and camera settings, per the plan. This is lower priority than 3.1–3.3.

### 3.6 Linux and emulated arm64 testing ✅ (step 8)

Per PLAN.md the board isn't used during development. The Java, C++ and Python suites and the
smoketest run in Ubuntu 24.04 containers, natively on x86-64 and as `linux/arm64` under QEMU
(`devTools/testing/linux/`, CI job `test-linux-arm64-emulated`). The arm64 smoketest runs as
`LINUX_RK3588_64`. The Orange Pi image itself is built and smoketested by `devTools/image/` (Phase 2
step 1).

| Suite | Linux x86-64 | Linux arm64 (QEMU) |
|---|---|---|
| Java | 484 tests, pass | 484 tests, pass with arm64 goldens (below) |
| C++ (photon-targeting, photon-lib) | 13 + 67 pass | 13 + 67 pass |
| Python | 76 pass | 76 pass |
| Smoketest | pass | pass as `LINUX_RK3588_64` |
| Wall time | ~10 min | ~56 min (mostly C++ compiles) |

Running on Linux found the logger hang and buffer overread, the server test's missing `web/`
resource, and the arm64 golden differences (findings 9-11).

### 3.6a Python tests (pytest) ✅

The photonlibpy tests are already pytest, and CI runs `pytest --import-mode=importlib photon-lib/py/test/` on Python 3.14. Locally they now run in a uv-managed venv (no Docker needed):

```bash
python -m pip install --user uv
cd photon-lib/py
python -m uv venv --python 3.12 .venv      # set UV_PYTHON_INSTALL_DIR if %APPDATA% isn't writable
python -m uv pip install --python .venv -e . pytest
cd ../..
photon-lib/py/.venv/Scripts/python -m pytest --import-mode=importlib photon-lib/py/test/
```

One upstream test (`test_SolvePNP_SQUARE`) failed on an angle-wrap comparison and is fixed (finding 7 in 3h).

### 3.7 Not in the plan, found here

- `photon-server` has **no tests**: the REST/websocket handlers and settings import/export are untested.
- `org.photonvision.estimation` (`photon-targeting`) has no direct tests. VIO will reuse its PnP and OpenCV helpers, so it should get direct tests early.
- C++ and Python coverage are not measured.

---

## 3a. Golden-output tests (step 1, done)

`photon-core/src/test/java/org/photonvision/vision/pipeline/golden/`:

| File | Role |
|---|---|
| `GoldenSnapshot` | Converts a pipeline result into a platform-neutral JSON snapshot. Targets are sorted by tag ID. Values are rounded to 6 decimals, quaternions to 9 |
| `GoldenFiles` | Writes the files in update mode; otherwise compares and lists every mismatch. Default tolerances: corners 0.5 px, translation 1 mm, rotation 0.1° (computed with a numerically stable `atan2` form), area 0.001, ambiguity and reprojection error 0.001 |
| `AprilTagGoldenTest` | 17 cases: the two single-tag images from `AprilTagTest` (36h11 and 16h5) plus all 15 photos in `testimages/2024`, run against the **2024 Crescendo** layout with multi-tag on. A guard test requires at least 3 cases with a multi-tag result (currently 11) |
| `GoldenFilesTest` | Unit tests for the comparator: changes just inside tolerance pass, just outside fail |

Goldens: `test-resources/golden/apriltag/*.json`.

**Usage**

```bash
./gradlew test                          # verify (also runs in CI)
./gradlew test -PupdateGolden           # rewrite goldens from current code, then review the git diff
```

**Checked:** a mutation (turning edge refinement off in `AprilTagPipeline`) made all 17 image cases fail, including a 13.4° rotation change on the single-tag image. The change was reverted.

**Sanity check of the captured 2024 values:** for the SpeakerCenter photos taken 19, 63 and 143 inches from the subwoofer, the multi-tag field x positions (15.08, 13.94, 11.92 m) are evenly spaced about as far apart as the stated distances. Camera height comes out at 0.71–0.76 m on most images, matching the README's ~29.75 in (0.756 m). A few images give a lower height (0.38–0.46 m: GeneralField3, GeneralField5, SpeakerCenter_143in). The goldens record **current** behavior, not ground truth; these outliers are worth a look in Phase 3, when pose accuracy matters.

**Build quirk (upstream):** running `./gradlew photon-core:test` **by itself** doesn't make `photon-targeting` register its JNI zip, so `photontargetingJNI` fails to load and unrelated tests (`PipelineManagerTest`, `VisionModuleManagerTest`, and others) fail. Run `./gradlew test` from the root, as CI does, or include a `photon-targeting` task in the same invocation. Filtering with `--tests` is fine for the golden tests, which don't use that library.

---

## 3b. Estimation tests (step 2, done)

`photon-targeting/src/test/java/org/photonvision/estimation/`: 47 synthetic known-answer tests. Each projects tag corners from a known camera pose through a known camera, then checks that the code recovers the pose. No images are involved.

| File | Covers |
|---|---|
| `EstimationTestUtil` | 1280×800 camera (fx 600), an optional OPENCV5 wide-lens distortion, projection that fails on off-image corners, noise, pose asserts |
| `OpenCVHelpTest` | NWU↔EDN axis mapping and round trips (including near 180°), Mat conversions, `reorderCircular`, corner/point helpers, bounding shapes, exact projection of known points, `distortPoints` vs OpenCV, undistortion |
| `SolvePnpTest` | IPPE square on 6 camera poses (0.6–6 m, oblique, pitched, rolled), with and without distortion; alternate-solution behavior; noise statistics; degenerate input; SQPnP with two tags |
| `VisionEstimationTest` | `getVisibleLayoutTags`; `estimateCamPosePNP` invalid inputs, single tag and multi-tag on the **2024 field**, unknown tags ignored, multi-tag vs single-tag under noise; **constrained solvePnP** (native), heading free and gyro-weighted |
| `EstimationGeometryTest` | `RotTrlTransform3d`, `CameraTargetRelation`, `TargetModel` |

**Coverage:** `org.photonvision.estimation` went from 0% to **90.8% line / 68.4% branch**. `photon-targeting` went from 23.5% to 34.6% line, and all Java from 48.4% to **51.5%**.

**Tolerances (clean corners):** 0.02% of distance in translation, 0.02° in rotation, 0.01 px reprojection. With lens distortion: 0.1° and 0.05 px (see finding 3).

### Findings

1. **Upstream bug, fixed in this fork: `RotTrlTransform3d(Pose3d initial, Pose3d last)`** (Java and C++). It set `rot = last − initial` (R_initial⁻¹·R_last), but `apply()` left-multiplies, so mapping `initial` onto `last` needs R_last·R_initial⁻¹. It was correct only when the rotations commute, such as pure yaw; a general 3D case was about 26° off. Nothing in this repo calls it, but it's public photon-lib API, so the fix is listed in `FORK_BASE.md`. Regression tests: `EstimationGeometryTest.twoPoseConstructor*` and `photon-targeting/src/test/native/cpp/RotTrlTransform3dTest.cpp`.
2. **IPPE degeneracy: an exactly head-on, centered tag.** With perfect corners of a tag exactly fronto-parallel on the optical axis, `solvePNP_SQUARE` returns a 180°-flipped pose for both solutions, with about 35 px reprojection error. It does report `ambiguity = 1.0`, so ambiguity filtering rejects it. A 1 cm offset avoids it. Real noise makes the exact case unlikely, but VIO code reusing this solver should check ambiguity and reprojection error.
3. **Undistortion residual.** OpenCV's iterative `undistortImagePoints` is accurate to under 0.02 px in the image center, but leaves about 0.17 px at the strongly distorted edges of a wide lens. `solvePnP` with distortion inherits this, so near-frontal close tags see up to 0.05° rotation error. This matters for VIO feature tracking near image edges.
4. **Multi-tag accuracy at distance is limited by rotation, not depth.** For tags 3 and 4 (coplanar, 0.57 m apart, about 31 px wide at 3 m) with 0.3 px corner noise, the median camera-position error is **0.28 m single-tag vs 0.09 m multi-tag**. Most of it is rotation error (about 1.7°) times distance. Depth error alone is about 1.6 cm. This supports the plan's fusion modes: gyro heading (mode b, or WPILib in mode c) removes the dominant error term.

## 3c. Calibration reference results (step 3, done)

`photon-core/.../pipeline/golden/CalibrationGoldenTest.java` (38 tests). It calibrates the 6 LifeCam sets in `test-resources/calibrationSquaresImg` and `calibrationCharucoImg` (squares and ChArUco, 640×480 and 1280×720) with both **mrcal** and **OpenCV**, once per run, and stores the result in `test-resources/golden/calibration/<set>_<solver>.json` (12 files).

| Check | Tolerance |
|---|---|
| fx, fy, cx, cy vs golden | 0.5 px |
| Distortion vs golden | compared through projection: rays through the central 80% of the image, projected with both models, may differ by at most 0.5 px. Raw coefficients aren't compared because different coefficient sets can describe the same lens |
| RMS reprojection error vs golden | 0.01 px |
| Observations used | exact |

Sanity checks that don't depend on the goldens: fx ≈ fy (1%), principal point within 12% of center, 0.05 < RMS < 2.5 px, at least 10 observations, horizontal FOV 45–75°, mrcal RMS ≤ OpenCV RMS, mrcal and OpenCV fx within 4%, and mrcal fx agreeing within 4% across sets of the same resolution. A guard test checks that the projection comparison catches a changed distortion.

Values: mrcal RMS 0.30–0.72 px, OpenCV 0.51–2.05 px (e.g. squares 640×480: mrcal fx 697.0 / RMS 0.34, OpenCV fx 704.8 / RMS 1.06). 1280×720 mrcal fx ranges 1123–1159 across sets.

## 3d. Cross-language packets and NT contract (step 4, done)

**Packet fixtures.** `photon-targeting/.../PacketFixtureTest.java` builds 5 pipeline results in Java (`empty_default`, `empty_with_metadata`, `apriltag_multitag`, `object_detection`, `many_targets`), with edge values such as `Long.MAX_VALUE` pong time, `Short.MAX_VALUE` IDs and more than 4 detected corners. It writes `test-resources/golden/packets/<name>.json` (encoded bytes as hex plus every field) and `manifest.json` (message schema hash). Quaternion components are 0, ±0.5 or ±1 so all three languages agree to the last bit.

| Language | Test | Checks |
|---|---|---|
| Java | `PacketFixtureTest` | encode = fixture bytes, decode = equal object, fields = fixture, schema hash = manifest |
| C++ | `photon-targeting/src/test/native/cpp/PacketFixtureTest.cpp` | decode fixture bytes, every field exact, re-encode = fixture bytes, schema hash = manifest |
| Python | `photon-lib/py/test/packetFixture_test.py` | same as C++ |

Checked: changing one byte of a yaw in a fixture failed the C++ test.

**NT topic contract.** `photon-lib/.../NTContractTest.java` connects a coprocessor-side `NTTopicSet` and a robot-side `PhotonCamera` on local NT instances. It finds every topic each side uses by reflection over their publisher/subscriber fields, then checks that every robot subscription is published by the coprocessor with the same type and every robot request is subscribed by it. Topics published elsewhere (`version`, LED mode, save-image commands) are an explicit allowlist that is itself checked for staleness. The coprocessor's 20 topics with types are in `test-resources/golden/nt/camera_topics.json`, and the C++ and Python clients are checked to use the same topic names. Checked: renaming `fpsLimitRequest` in `NTTopicSet` failed 2 tests.

## 3e. More pipeline goldens and mocked object detection (step 5, done)

`PipelineGoldenTest` (54 tests) reuses the step-1 snapshot format:

| Suite | Cases | Notes |
|---|---|---|
| ArUco | 16 | `tag1_640_480` plus the 15 photos in `testimages/2024`, 36h11, multi-tag on the 2024 layout |
| Reflective | 25 | all 13 WPI 2019 images (dual-target grouping) and 12 WPI 2020 blue-goal images (PnP on the 2020 high goal) |
| Colored shape | 12 | polygon triangle/quad/custom at accuracy 30% (upstream test setting) and 95%, plus 6 powercell circle images |

Known-answer checks on top of the goldens: 2 targets on the 2019 HighRes image, the 2020 `224in_Left` pose within 5 cm of its stored value, ArUco tag 1 found, triangles and quads found at accuracy 95%, every suite finding targets in more than half its cases.

**Object detection without an NPU.** `common/configuration/FakeModelRegistry` (test-only) installs a scripted `Model`/`ObjectDetector` into `NeuralNetworkModelManager`. `ObjectDetectionMockTest` (5) checks the pipeline's post-processing on x86: confidence and NMS passed through, area and aspect-ratio filters, largest-first sorting, the target cap, class IDs and confidences carried through, and yaw/pitch from the box center. Golden: `test-resources/golden/objectdetection/scene.json`.

## 3f. Pipeline-settings round trip (step 6, done)

`common/configuration/PipelineSettingsRoundTripTest` (25 tests) covers every type listed in `CVPipelineSettings`'s `@JsonSubTypes` (ColoredShape, Reflective, DriverMode, AprilTag, Aruco, ObjectDetection), through the same Jackson path the config database uses:

- defaults survive save and reload;
- **every field** is set to a non-default value (by reflection, recursing into nested settings objects), saved and reloaded, and compared field by field: no field is lost;
- `equals()` must notice every field and `hashCode()` must match after a reload (see finding 2);
- the default JSON of each type is a golden (`test-resources/golden/settings/<Type>.json`), so a renamed or removed field shows up in review;
- the allowlists are checked for stale entries.

A new Stereo VIO settings type added to `@JsonSubTypes` is picked up automatically.

## 3g. Server and frontend tests (step 7, done)

**`photon-server`** had no tests. `photon-server/src/test/java/org/photonvision/server/ServerApiTest.java` (7 tests) starts the real Javalin server on a free port with the config in a temporary folder and calls it over HTTP: status, settings export (a zip with the config database), upload validation for settings, field layout and hardware/network config, unknown camera lookups, bad JSON, unknown routes and the CORS header. Successful uploads aren't tested: they end in `restartProgram()`, which calls `System.exit` off Linux.

**Vitest** is set up in `photon-client` (`vitest.config.ts`, `pnpm test-unit`, tests in `src/**/__tests__/`): 18 tests for `MathUtils`, `ColorPicker` (RGB→HSV checked against OpenCV's 8-bit HSV for 10 colors, plus range widening, expanding and shrinking) and `PhotonUtils`.

**Playwright smoke tests** (`photon-client/tests/smoke.spec.ts`, 6 tests): dashboard, camera settings, settings, camera matching and not-found pages load without uncaught page errors and show their main content, plus the status endpoint. Checked: two mutated assertions failed as expected. The upstream `input.spec.ts` also passes.

**Running Playwright on Windows.** `playwright.config.ts` doesn't start the backend on Windows, and `./gradlew photon-server:run` can't load `photontargetingJNI` there (the same JNI packaging quirk as `photon-core:test`). Run the shadow jar from any scratch folder instead:

```bash
./gradlew photon-targeting:jar vio-jni:jar photon-server:shadowJar
java -jar photon-server/build/libs/photonvision-<version>-winx64.jar   # from a scratch folder
cd photon-client && pnpm exec playwright test --project=chromium
```

## 3h. Coverage gate (step 8, done)

`devTools/testing/coverage_gate.py` compares each Java module's JaCoCo line and branch coverage with `devTools/testing/coverage_baseline.json` and fails on a drop of more than 0.25 percentage points. A module in the baseline with no report fails, and a new module only warns. CI's `build-gradle` job runs the gate's own tests (`test_coverage_gate.py`) and then the gate after `./gradlew test jacocoTestReport`, and uploads the measured numbers as the `coverage-measured` artifact.

```bash
./gradlew test jacocoTestReport
python devTools/testing/coverage_gate.py            # check
python devTools/testing/coverage_gate.py --update   # raise the baseline after adding tests; commit the JSON
```

The baseline was measured on Windows. CI runs on Linux, where a few OS-dependent branches differ; the tolerance covers that. If the first CI run disagrees by more than that, take the baseline from the `coverage-measured` artifact.

**Coverage after steps 1–8** (Windows, this commit), against the fork base in §2:

| Module | Lines | Line % | Branch % | Method % | Classes |
|---|---|---|---|---|---|
| `photon-core` | 5623/9824 | 57.2% | 41.0% | 57.1% | 243/312 |
| `photon-lib` | 939/1480 | 63.4% | 51.1% | 59.6% | 13/14 |
| `photon-server` | 190/1285 | 14.8% | 4.6% | 29.2% | 8/20 |
| `photon-targeting` | 1170/3360 | 34.8% | 13.7% | 41.3% | 41/62 |
| **All measured** | 7922/15949 | 49.7% | 31.4% | 52.4% | 305/408 |

`photon-core` branch coverage went from 33.8% to 41.0% and `photon-targeting` line from 23.5% to 34.8%. The "all measured" line total fell from 51.5% (after step 2) to 49.7% only because `photon-server` now has a report and joins the denominator; no module went down.

### Findings from steps 3–8

1. **Polygon accuracy semantics.** `FindPolygonPipe` uses an approximation epsilon of (100 − accuracy)% of the perimeter, so the default accuracy of 10% (epsilon 90% of the perimeter) collapses every contour to a line, and triangles and quadrilaterals are never found. They're found at about 90% and above. Upstream's own test uses 30%, which also finds nothing.
2. **Settings `equals()` ignored many fields: fixed.** `CVPipelineSettings.equals` skipped auto exposure, auto white balance and `blockForFrames`, and Reflective, DriverMode, ObjectDetection and ArUco settings had no `equals()` of their own, so their fields were invisible. All now compare and hash every persisted field (and `NumberCouple` gained the `hashCode()` its `equals()` lacked). `PipelineSettingsRoundTripTest` now requires `equals()` to see every field and `hashCode()` to survive a reload.
3. **photonlibpy doesn't subscribe to `cameraIntrinsics` / `cameraDistortion`.** By design: a Python client doesn't need a coprocessor camera's calibration. `NTContractTest` lists it as an intentional difference.
4. **LifeCam calibration.** The principal point sits 7–10% above center at 1280×720 on every set and with both solvers, so it's the lens, not noise. mrcal always fits better than OpenCV (RMS 0.30–0.72 vs 0.51–2.05 px).
5. **2020 reflective poses** come out about 0.6 m beyond the distances in the image names. Upstream's test already calls these "not accurate". Worth a look in Phase 3.
6. **Upstream bug, fixed: backend crash on Windows.** OSHI can't read the process table when Windows performance counters are broken, and `SystemMonitor.logSystemInformation` dereferenced the null result, so `Main` died before the server started. Now guarded (see `FORK_BASE.md`).
7. **Upstream Python test failure, fixed:** `test_SolvePNP_SQUARE` compared rotation angles without wrapping, so +π vs −π failed.
8. **Python tests now run locally** in a uv-managed venv (Python 3.12) instead of Docker; see 3.6a.
9. **Upstream test hang and native bug, fixed: `FileLoggerTest`.** On Linux it watched `/var/log/kern.log`; where that file doesn't exist (containers, journald-only systems) it hung forever in `stop()`, because `wpi::FileLogger`'s reader thread blocks on an inotify descriptor with no watch and its destructor joins that thread. `KernelLogLogger` uses the same path in production, so a board without `kern.log` would hang on shutdown the same way. The test now watches a temp file it writes. Running it also exposed `getNewLines` passing a non-null-terminated buffer to `NewStringUTF`, now fixed.
10. **`ServerApiTest` needs a `web/` resource**, which only exists after the UI is built. A test-only placeholder page fixes it.
11. **AprilTag results differ slightly on arm64.** 3 of 18 AprilTag goldens differ from x86 by more than the tight tolerances: up to 3.5 mm in multi-tag position, and 0.43° rotation and 0.008 ambiguity on a single far tag (`2024_Amp_85in`). The other 15 and all 54 pipeline goldens match exactly. It's floating point rounding (fused multiply-add and different SIMD paths in OpenCV and the AprilTag detector), amplified by small, distant tags. Those cases have `.arm64.json` variants, used only on arm64, so both architectures keep the tight tolerances (`devTools/testing/linux/README.md`). For VIO: results on the Orange Pi will not be bit-identical to x86 development runs, so cross-architecture comparisons need tolerances of this order.

---

## 4. Proposed order of work

| # | Work | Why first |
|---|---|---|
| 1 ✅ | Golden-output harness + AprilTag (single tag **and multi-tag**) goldens | The pose path VIO will build on; tightest regression net |
| 2 ✅ | Direct tests for `photon-targeting` `estimation` (PnP, OpenCV helpers) | Shared by AprilTag multi-tag and future VIO |
| 3 ✅ | Calibration reference results (OpenCV + mrcal) | VIO accuracy depends on calibration; Phase 8 baseline |
| 4 ✅ | Cross-language packet fixtures + NT topic contract test | Protects the robot-side API that modes (b) and (c) will extend |
| 5 ✅ | Goldens for ArUco, reflective, colored shape; mocked OD post-processing | Completes the plan's pipeline list |
| 6 ✅ | Pipeline-settings round-trip for all types | Groundwork for the new Stereo VIO pipeline type |
| 7 ✅ | `photon-server` handler tests; Vitest/Playwright smoke tests | Lower risk for VIO work |
| 8 ✅ | Coverage gate in CI: no PR may lower module line or branch coverage below this baseline | Locks in progress |

---

## Appendix: per-package coverage

#### `photon-core` by package

| Package | Lines | Line % | Branch % |
|---|---|---|---|
| `org.photonvision.common.hardware.metrics` | 0/300 | 0.0% | 0.0% |
| `org.photonvision.vision.camera.csi` | 0/144 | 0.0% | 0.0% |
| `org.photonvision.common.hardware.metrics.proto` | 0/34 | 0.0% | — |
| `org.photonvision` | 0/13 | 0.0% | 0.0% |
| `org.photonvision.vision.objects` | 13/176 | 7.4% | 16.7% |
| `org.photonvision.common.networking` | 31/321 | 9.7% | 4.2% |
| `org.photonvision.vision.camera.USBCameras` | 63/424 | 14.9% | 16.7% |
| `org.photonvision.common.hardware.gpio` | 39/124 | 31.5% | 33.3% |
| `org.photonvision.vision.pipeline.result` | 28/78 | 35.9% | 58.3% |
| `org.photonvision.common.hardware` | 123/321 | 38.3% | 25.0% |
| `org.photonvision.common.dataflow.networktables` | 170/423 | 40.2% | 19.2% |
| `org.photonvision.common.util.math` | 26/64 | 40.6% | 0.0% |
| `org.photonvision.common.util.numbers` | 31/70 | 44.3% | 19.2% |
| `org.photonvision.vision.frame.provider` | 104/207 | 50.2% | 33.3% |
| `org.photonvision.common.configuration` | 646/1261 | 51.2% | 38.2% |
| `org.photonvision.common.dataflow.events` | 14/27 | 51.9% | — |
| `org.photonvision.common.util.file` | 60/108 | 55.6% | 39.3% |
| `org.photonvision.vision.processes` | 634/1127 | 56.3% | 39.5% |
| `org.photonvision.common.util` | 201/330 | 60.9% | 46.0% |
| `org.photonvision.common.logging` | 156/240 | 65.0% | 44.0% |
| `org.photonvision.vision.calibration` | 107/162 | 66.0% | 32.7% |
| `org.photonvision.vision.pipeline` | 725/1015 | 71.4% | 30.5% |
| `org.photonvision.vision.camera` | 141/197 | 71.6% | 38.8% |
| `org.photonvision.vision.aruco` | 43/59 | 72.9% | 33.3% |
| `org.photonvision.common.dataflow` | 62/85 | 72.9% | 50.0% |
| `org.photonvision.vision.target` | 355/470 | 75.5% | 45.3% |
| `org.photonvision.vision.pipe.impl` | 1032/1365 | 75.6% | 48.6% |
| `org.photonvision.vision.opencv` | 237/307 | 77.2% | 51.7% |
| `org.photonvision.common` | 17/22 | 77.3% | 66.7% |
| `org.photonvision.common.dataflow.websocket` | 82/94 | 87.2% | 50.0% |
| `org.photonvision.vision.frame.consumer` | 80/91 | 87.9% | 52.8% |
| `org.photonvision.vision.frame` | 134/143 | 93.7% | 72.2% |
| `org.photonvision.vision.pipe` | 11/11 | 100.0% | — |
| `org.photonvision.common.dataflow.statusLEDs` | 5/5 | 100.0% | — |
| `org.photonvision.vision.apriltag` | 4/4 | 100.0% | — |

#### `photon-lib` by package

| Package | Lines | Line % | Branch % |
|---|---|---|---|
| `org.photonvision.simulation` | 500/873 | 57.3% | 46.3% |
| `org.photonvision` | 432/598 | 72.2% | 57.1% |
| `org.photonvision.timesync` | 7/9 | 77.8% | 75.0% |

#### `photon-targeting` by package

| Package | Lines | Line % | Branch % |
|---|---|---|---|
| `org.photonvision.estimation` | 0/412 | 0.0% | 0.0% |
| `org.photonvision.common.networktables` | 0/121 | 0.0% | 0.0% |
| `org.photonvision.targeting.serde` | 0/0 | — | — |
| `org.photonvision.proto` | 136/1789 | 7.6% | 0.4% |
| `org.photonvision.common.hardware` | 47/139 | 33.8% | 9.3% |
| `org.photonvision.utils` | 19/39 | 48.7% | — |
| `org.photonvision.jni` | 125/227 | 55.1% | 31.0% |
| `org.photonvision.targeting` | 166/251 | 66.1% | 38.8% |
| `org.photonvision.struct` | 80/116 | 69.0% | — |
| `org.photonvision.common.dataflow.structures` | 114/154 | 74.0% | 62.0% |
| `org.photonvision.targeting.proto` | 102/112 | 91.1% | 100.0% |
