# Where VIO spends its time

**Which build:** the times on the Orange Pi 5 are from commit [`2bfd3094`](https://github.com/That-OTTER-Nav/That-OTTER-Nav/commit/2bfd3094) (2026-12-31), before the last fix to VIO. Those of 2026-12-26 are from `47efe39c`.
The commits of the builds of 2026-12-27 were not recorded. None of it was measured again, and the errors given here are only for
comparing within a table. Current accuracy: [BENCHMARKS.md](BENCHMARKS.md).

> The first sections describe VIO as it was before 2026-12-27, when it still waited for tags and place
> recognition. [Timings from the board](#on-the-orange-pi-5-2026-12-31) are at the end. What changed: [the searches](#done-tags-and-place-recognition-beside-vio-2026-12-27) and [the images](#done-smaller-tracking-images-and-fewer-row-scans-2026-12-27).

**AprilTag detection is the biggest cost: about 80 % of each frame at 1280x816.** It runs on one
thread, at full size, and VIO waits for it. Without tags, no step stands out; matching between the
left and right image is the largest. The slowest frames are slow because of place recognition.

All times are from a desktop PC, except in [the last section](#on-the-orange-pi-5-2026-12-31).

## Average frame

Milliseconds per frame, mode b (with IMU), four cores.

| Step | V1_02, 752x480 | V1_02, 1280x816 | MH_02, 1280x816 | V1_01 with tags, 1280x816 |
|---|---:|---:|---:|---:|
| Detecting and using tags | | | | 37.5 |
| Matching left to right | 2.0 | 2.7 | 3.4 | 2.1 |
| Rectifying both images | 0.9 | 2.4 | 2.4 | 2.3 |
| Tracking from the last frame | 1.2 | 1.5 | 1.6 | 1.2 |
| Place recognition | 0.8 | 1.5 | 1.8 | 1.1 |
| Image pyramids | 0.5 | 1.2 | 1.2 | 1.1 |
| Motion from the tracks (PnP) | 0.8 | 1.1 | 1.1 | 0.6 |
| Finding new corners | 0.3 | 0.7 | 1.6 | 0.2 |
| Everything else, filter included | 0.3 | 0.4 | 0.4 | 0.4 |
| **Total** | **6.7** | **11.4** | **13.5** | **46.5** |
| 95th percentile | 13.0 | 22.5 | 25.5 | 57.1 |

- **The filter costs almost nothing:** under 0.1 ms with the IMU. Mode a takes as long as mode b.
- **Four cores instead of one** cut the time without tags to a little under half (V1_02: 16.1 to
  6.7 ms at 752x480, 25.2 to 11.4 ms at 1280x816). Pyramids, PnP, corners and tag detection gain
  little or nothing from the extra cores.

## Slow frames

Place recognition runs up to four times a second, and only on some frames. At 1280x816 it adds about
15 ms to the slowest 5 % of frames, 9 to 10 ms of it for finding ORB features. The rest is comparing
with stored views and storing new ones.

## Faster tag detection

Four cores; whole-frame averages.

| Tag detection | 752x480, ms | 1280x816, ms |
|---|---:|---:|
| Now: one thread, full size | 22.1 | 46.5 |
| Four threads | 12.8 | 24.0 |
| One thread, half size | 11.0 | 22.5 |
| Four threads, half size | 8.3 | 14.7 |

Half size finds fewer tags. On PennCOSYVIO's real tags, 35 % fewer frames gave a tag correction. What
that does to accuracy is unclear: the position error rose on four of seven recordings and fell on
three (RMS in meters, field frame):

| | MH_04 | V1_01 | V1_03 | af | as | bf | bs |
|---|---:|---:|---:|---:|---:|---:|---:|
| Full size | 0.164 | 0.071 | 0.026 | 0.136 | 0.114 | 0.218 | 0.111 |
| Half size | 0.106 | 0.084 | 0.027 | 0.164 | 0.133 | 0.119 | 0.086 |

## What it means for the Orange Pi 5

The [ablation study](ABLATION.md) estimates 3 to 4 times the desktop time, from Geekbench scores. By
that estimate, a 1280x816 frame would average 34 to 54 ms without tags and 140 to 185 ms with them as
they run now. The plan's target is 60 fps with less than 20 ms, or about 4 to 7 ms on this PC.
VIO has become faster since: [it now keeps up with about 60 fps](#on-the-orange-pi-5-2026-12-31).

## Done: tags and place recognition beside VIO (2026-12-27)

Both searches now run on threads of their own, in the server by default. Each takes the newest frame when
it is done with its last one. VIO keeps the filter's state for the frames since; a result is applied to the
frame it came from and the filter steps after it are run again, which took 1.6 ms at most in the fastest runs.

Milliseconds per frame, mode b, four cores. **The PC was busy with other work**, which made these about 1.3
times the quiet times above, so compare them only with each other. Best of five alternating runs.

| Recording | VIO waits | Beside VIO | 95th percentile, waits | Beside |
|---|---:|---:|---:|---:|
| V1_01 with tags, 752x480 | 27.2 | 7.1 | 38.1 | 9.8 |
| V1_01 with tags, 1280x816 | 57.9 | 11.5 | 82.5 | 16.4 |
| V1_02, 1280x816 | 15.1 | 12.9 | 29.3 | 20.4 |
| MH_02, 1280x816 | 17.8 | 14.7 | 34.6 | 23.0 |

**A late tag is as good as one on time.** Searching the same frames, applied at once or late (RMS position
error in meters, field frame, geometric mean of the seven recordings with tags; no place recognition):

| Frames searched | On time | Late | How late |
|---|---:|---:|---:|
| Every one | 0.101 | 0.102 | 1 frame |
| Every 3rd | 0.119 | 0.121 | 3 frames (150 ms) |
| Every 5th | 0.115 | 0.119 | 5 frames (250 ms) |

No recording differed by more than 4 mm. The rise with fewer frames comes almost only from PennCOSYVIO "bf" (0.231
to 0.440 m), and that is chance: "bf" jumps between about 0.22 and 0.44 m with changes as small as the
corner threshold, with the same median error (0.08 m). The other recordings got no worse on average. Place
recognition beside VIO, 50 ms late, left the error of four EuRoC recordings without tags the same (0.055 m).

On Linux the two threads inherit VIO's CPU cores: if `vioCores` in `compute.json` names only one or two,
the searches share them.

## Done: smaller tracking images, and fewer row scans (2026-12-27)

- **Video Motion Tracking Dimensions** on the VIO page (`tracking_width`, `vioReplay --tracking-width`):
  VIO tracks on a smaller image, made in the same step as rectification. Tags are still looked for in the
  full one. **The server's default is 640 wide**; narrower cameras keep their own size. `vioReplay` and
  recordings made by the server without the setting stay at full size, so earlier results repeat.
- **Row scan every fifth frame** (`stereo_rescue_every`): features without a left-right match are searched
  for along the row every fifth frame, and whenever fewer than 90 have one. On by default.

Milliseconds per frame at 1280x816, tags and places beside VIO, four cores; best of five alternating
rounds on a PC with other work. Error: mean ATE of eight EuRoC recordings enlarged to 1280x816 (60 s each).

| Tracking image | V1_01 with tags | V1_02 | MH_02 | Error, m |
|---|---:|---:|---:|---:|
| 1280x816, row scan every frame (before) | 11.7 | 12.2 | 14.6 | 0.074 |
| 1280x816 | 10.4 | 10.3 | 11.5 | 0.076 |
| 960x612 | 6.6 | 7.2 | 9.1 | 0.056 |
| 800x510 | 5.8 | 6.4 | 8.0 | 0.036 |
| 640x408 | 5.5 | 5.9 | 7.1 | 0.036 |
| 480x306 | 4.7 | 4.9 | 6.0 | 0.036 |
| 320x204 | | | | 0.052 |

- **Full size is the worst choice for wide images.** In V1_03, which is fast, it lost track (2.7 m; 0.8 m at
  960). Without V1_03 the error is 0.046 m at 1280 and 0.036 m at 640. Likely cause, not tested: the same
  turn moves the picture by twice as many pixels, beyond what the tracker's search reaches.
- **At 640 wide it is inside the 4 to 7 ms** that the plan's Orange Pi target allows for, except for MH_02,
  which is just over.
- **For the row scan alone, accuracy did not change:** 0.071 m both ways over all 11 EuRoC recordings. With
  tags the mean went from 0.102 to 0.108 m, all of it from "bf" (see above).
- **With tags, half size was better on PennCOSYVIO's real tags** and mixed on the drawn-in ones: 0.085 m
  against 0.108 m over all seven, but MH_04 got worse (0.137 to 0.345 m). Those images are 752 wide, so
  this is 376, smaller than the default.

The default was also checked on the original 752x480 recordings, whole length:

| | Error at 752, m | Error at 640, m | Lost at 752 | Lost at 640 |
|---|---:|---:|---:|---:|
| 11 EuRoC, no tags | 0.071 | 0.061 | 939 | 859 |
| 4 PennCOSYVIO, with tags | 0.164 | 0.113 | 262 | 227 |

Most of the gain comes from three recordings: V2_01 (0.127 to 0.055 m), V2_03 (0.521 to 0.198 m) and "bf",
whose 0.44 m is chance (see above). Without them there is little difference: 0.053 and 0.054 m for the
other nine EuRoC, 0.118 and 0.108 m for the other three with tags. V1_03 got worse (0.031 to 0.041 m).

## Tried and left out: cropping to what both cameras see

Rectification already crops both images to the view they share at a distance. What is left is a strip at the
left image's left edge that the right camera cannot see: 3 % of the image for things 2 m away and 6 to 7 %
at 1 m (cameras 11 cm apart). Tried in a scratch copy: removing that strip, and cropping further so that
fewer pixels keep more detail. ATE is the mean; "lost" counts frames without a measured motion.

| 1280x816, eight recordings | Tracking image | Error, m | Lost | V1_02, ms |
|---|---|---:|---:|---:|
| Resized only | 640x408 | 0.036 | 300 | 5.9 |
| Without the strip for 2 m | 624x411 | 0.036 | 302 | 5.7 |
| Without the strip for 1 m | 600x409 | 0.035 | 323 | |
| Top and bottom eighth removed | 640x306 | 0.037 | 550 | |
| Middle 85 % kept | 640x408 | 0.040 | 575 | 6.2 |
| Middle 70 % kept | 640x409 | 0.045 | 1060 | |

| Original 752x480, eight EuRoC and two PennCOSYVIO | Tracking image | Error, m | Lost |
|---|---|---:|---:|
| Full | 752x480 | 0.071 | 542 |
| Without the strip for 2 m | 728x480 | 0.069 | 562 |
| Without the strip for 1 m | 704x480 | 0.070 | 584 |
| Resized only | 480x306 | 0.076 | 512 |
| Middle 85 % kept | 480x306 | 0.066 | 830 |
| Middle 70 % kept | 480x307 | 0.092 | 1523 |

- **The strip:** no difference in error or time that stands out from the noise.
- **Cropping further loses track 1.6 to 3.5 times as often.** The one better mean (85 % at 480 wide) comes
  from a single recording, MH_02, and does not hold at 1280x816.
- It could be worth another look with cameras much farther apart, where the strip is wider.

## Next

1. **Check the default with the real cameras.** The 1280x816 images are enlarged, so they hold less detail.
2. **On the board:** both pyramids at the same time, integer rectification tables (same accuracy; neither
   saved a clear amount here), and the 2D or graphics hardware if it is still too slow.

## How it was measured

- i9-11900K, OpenCV's SIMD limited to 128 bits like the board's, one run at a time, pinned to four
  cores (or one). Fastest of three runs (two for the tag settings).
- First 400 frames of each recording (300 for the tag settings), without the first 20. Reading images
  from disk is not included.
- The 1280x816 images are EuRoC's enlarged, not real ones. They have the right number of pixels but
  less fine detail, so a real camera may give more corners.
- The tags in the EuRoC recordings are drawn in. The accuracy table uses whole recordings.
- vio-core at `47efe39c`, with timers added in a scratch copy that is not in the repository. The
  copy gave exactly the same poses as the normal build, at the same speed.
- The runs of 2026-12-27: `vioReplay --background 0,0` (beside VIO) against without. The accuracy runs give
  the delay in image time instead (`--background 130,50`), so that they repeat exactly.

## On the Orange Pi 5 (2026-12-31)

**It keeps up with about 60 fps at 1280x800.** Milliseconds per frame on the board for `v00` of six simulated scenarios,
rendered at 60 fps and 1280x800, tracked at 640 wide, with tags and places searched beside VIO on the small cores. First 400
frames without the first 20 results, better of two runs, which differed by at most 0.2 ms on average:

| | Mean, IMU | 95th percentile | Slowest | Mean, IMU and tags | Mean, cameras only | Dropped at 60 fps, IMU | Dropped, IMU and tags |
|---|---:|---:|---:|---:|---:|---:|---:|
| teleop_trace_2024 | 9.9 | 12.7 | 19.5 | 10.4 | 9.8 | 0 | 0 |
| auto_trace_2024 | 10.3 | 16.2 | 25.3 | no tag in view | 10.1 | 0 | |
| auto_2026_welded_tank | 10.6 | 14.5 | 19.7 | 11.2 | 10.5 | 0 | 0 |
| teleop_2024_hard_trace | 10.9 | 15.0 | 23.4 | 11.6 | 11.1 | 0 | 0 |
| auto_2023_chargedup_tank | 11.6 | 15.0 | 29.4 | 12.1 | 11.3 | 0 | 0 |
| teleop_2025_welded_reef | 15.1 | 22.5 | 37.5 | 15.5 | 14.8 | 1.6% | 1.9% |

- **Dropped** is worked out, not observed: the measured times, one after the other, with a pair arriving every 16.7 ms and the
  server's queue, in which two may wait and the oldest is dropped. From a pair's arrival to its result it was 10 to 18 ms in the
  median, and up to 17 ms in 95 of 100 cases, but 44 to 47 ms on the 2025 field.
- **There is little to spare.** At 90 fps the 2025 drive would lose a quarter of its pairs, the others up to 8%.
- Two cameras ran normal pipelines beside it, as below. The board reached 59 C, and the fast cores stayed at 2352 MHz.

`taskset -c 4-7 vioReplay <drive> --mode vio --imu-noise-scale 10 --threads 4 --tracking-width 640 --background 0,0
--background-cpus 0-3 --out-dir <folder>`, and `--tags` for the tags.

### On real recordings

These are the EuRoC flights, recorded at 20 fps, so the image changes more from one frame to the next. Milliseconds per frame, measured on the board, with the server's defaults: 640-wide tracking images, tags and places searched
beside VIO. First 400 frames without the first 20, best of three runs. No tags in view.

| | MH_02 | V1_01 | V1_02 | V2_03 | MH_02, 1280x816 | V1_02, 1280x816 |
|---|---:|---:|---:|---:|---:|---:|
| Cameras and IMU, mean | 14.8 | 9.8 | 11.7 | 12.2 | 15.4 | 12.3 |
| Cameras and IMU, 95th percentile | 23.4 | 13.0 | 17.6 | 18.4 | 24.5 | 17.0 |
| Cameras and IMU, slowest | 35.0 | 21.3 | 27.1 | 24.1 | 32.2 | 29.8 |
| Cameras only, mean | 14.2 | 9.7 | 11.6 | 12.0 | 15.0 | 12.2 |
| Cameras only, 95th percentile | 23.3 | 13.5 | 18.3 | 18.7 | 23.9 | 18.2 |

- The averages of the three runs differed by at most 0.4 ms.
- **The board was not idle.** Our image was running with two cameras on normal pipelines, which used about three of the eight
  cores. `vioReplay` ran on the four fast cores (4 to 7) with the same priority as the server (nice -10). They stayed at
  2352 MHz, and the board reached 64 C.
- **The poses agree with the PC's.** In the two recordings compared, MH_02 at both sizes and V2_03, they were 0.4 to 0.8 cm
  apart on average.
- **Not measured:** live cameras with VIO in the server, tight fusion, and long runs in a hot robot.

The same on four cores of an i9-11900K with nothing else running and OpenCV limited to 128-bit SIMD, at 752x480:

| | MH_02 | V1_01 | V1_02 | V2_03 |
|---|---:|---:|---:|---:|
| Cameras and IMU, mean | 4.8 | 3.1 | 3.8 | 3.9 |
| The same with tight fusion, mean | 4.9 | 3.3 | 3.9 | 4.0 |

So the busy board takes 3.1 to 3.2 times as long, within the factor of 3 to 4 assumed in [ABLATION.md](ABLATION.md#hardware).

`taskset -c 4-7 vioReplay <recording> --mode vio --imu-noise-scale 10 --threads 4 --max-frames 400 --tracking-width 640
--background 0,0 --out-dir <folder>`; the times are in `timing.csv`. Cameras only is `--mode vo`.
