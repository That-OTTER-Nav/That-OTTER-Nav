# QuestNav against our VIO

Our VIO's results on the real recordings were measured with commit [`1c9de474`](https://github.com/That-OTTER-Nav/That-OTTER-Nav/commit/1c9de474) (2026-12-31), those in simulated matches with [`cde8896f`](https://github.com/That-OTTER-Nav/That-OTTER-Nav/commit/cde8896f) (2026-12-31).

**On the only recordings that let us compare directly, a Quest 3 was more accurate than our VIO in 15 of
16 runs:** 2.6 cm against 4.1 cm in the median, with the settings a robot has by default. We have no headset; the recordings are from
[a study at Duke](https://arxiv.org/abs/2508.08642) and show a person walking in a room, not a robot.
Nothing here says how a headset does on a robot, with its speeds, impacts and vibration.

## A real Quest 3 on the same runs

The study put a Quest 3, a Vision Pro and a RealSense D435i on one helmet, under motion capture. We ran
our VIO on the D435i's images and IMU, and scored the
headsets' own logs the same way. Scene 1: 16 runs of 16 to 36 s. RMS position error in cm;
50 and 75 are the study's slower and faster runs:

| Run | Quest 3 | Vision Pro | BASALT, same camera | Ours (VIO), default settings | Ours, both corrections off | The same, started right |
|---|---:|---:|---:|---:|---:|---:|
| Inspecting, bare walls, 50 | 2.7 | 2.8 | 5.4 | 2.7 | 3.8 | 4.5 |
| Inspecting, bare walls, 75 | 2.4 | 2.1 | 4.4 | 3.5 | 3.2 | 3.3 |
| Inspecting, textured walls, 50 | 2.1 | 1.6 | 3.6 | 3.1 | 2.4 | 2.6 |
| Inspecting, textured walls, 75 | 2.0 | 1.5 | 4.8 | 4.3 | 3.4 | 3.5 |
| Patrolling, bare walls, 50 | 3.9 | 3.5 | 11.5 | 20.2 | 20.7 | 9.6 |
| Patrolling, bare walls, 75 | 4.2 | 3.4 | 11.6 | 12.3 | 10.4 | 13.1 |
| Patrolling, textured walls, 50 | 3.9 | 3.8 | 16.1 | 9.5 | 10.0 | 9.7 |
| Patrolling, textured walls, 75 | 3.1 | 3.1 | 18.0 | 14.6 | 39.8 | 9.4 |
| Turning, bare walls, 50 | 1.5 | 1.3 | 2.9 | 3.0 | 4.4 | 3.6 |
| Turning, bare walls, 75 | 1.4 | 1.1 | 2.6 | 6.5 | 4.6 | 4.5 |
| Turning, textured walls, 50 | 1.4 | 0.8 | 3.0 | 3.8 | 2.6 | 3.6 |
| Turning, textured walls, 75 | 1.7 | 0.9 | diverged | 3.9 | 3.3 | 4.4 |
| Sidestepping, bare walls, 50 | 3.6 | 4.2 | 5.9 | 5.1 | 6.0 | 6.6 |
| Sidestepping, bare walls, 75 | 3.5 | 3.9 | 4.6 | 6.4 | 7.4 | 7.9 |
| Sidestepping, textured walls, 50 | 2.7 | 3.3 | 3.9 | 2.1 | 4.0 | 4.1 |
| Sidestepping, textured walls, 75 | 2.4 | 2.6 | 7.3 | 3.7 | 4.7 | 5.1 |
| **Median** | **2.6** | **2.7** | **5.1** | **4.1** | **4.5** | **4.5** |
| Mean | 2.7 | 2.5 | n/a | 6.6 | 8.2 | 6.0 |

- **BASALT** ran on the same images, as a check on them. One run diverged. In the median it was
  at 5.1 cm, a little behind ours and twice as far off as the headsets, so a good part of the gap comes with this camera: two narrow
  lenses 5 cm apart. In our [placement study](../placement/README.md) 6 cm gave 1.9 times the error of
  20 cm. The Quest 3 sees far more of the room.
- **The start.** The recordings begin with the head already moving; our VIO expects to start at rest, as a
  robot does. The last column gives it the true pose and speed at the start and nothing after. That
  cannot be had in practice; it shows what the start costs. Our VIO now notices such a start and trusts
  its first idea of "down" less. These runs were looked at while that change was made, so
  they are not an independent check of it. Starts at rest are unchanged. On a robot it also knows how the camera is mounted, which helps
  more ([PHASE3_STATUS.md](../../vio-core/PHASE3_STATUS.md#starting-while-moving)).
- **The headsets are probably better than 2.6 cm.** Their errors resemble each other (correlation 0.5 on
  average, above 0.7 in 9 runs), although they share no parts, and nearly everything fits the
  motion capture better when made 2 to 3% larger. Both point to an error in the reference. With the
  scale fitted too, the Quest 3 is at 1.5 cm and ours at 3.6 cm, or 3.3 cm with both corrections off.
- **The study's own figure** for the Quest 3 is 4.5 cm. It scores differently, so the two are not to be mixed.
- **In the headset's favor:** it had been on for about 20 s before the scored part and may have mapped the
  room. **In every system's favor:** a time offset per run and a lever arm per device were fitted to the
  truth, because neither is published.
- **Not covered:** driving speeds, impacts, a field's size, a robot's vibration, AprilTags.

## Everything else

| | Ours | QuestNav |
|---|---|---|
| Latency | 9 to 14 ms from capture to result, on a desktop; 10 to 15 ms of computing on average on an Orange Pi 5 ([SPEED.md](SPEED.md#on-the-orange-pi-5-2026-12-31)) | not published |
| Cost | about $300 by [one forum estimate](https://www.chiefdelphi.com/t/is-it-worth-the-time-price-to-invest-in-questnav/498951): Orange Pi 5 $100, two cameras $100 each. Bare OV9281 modules [cost less](https://www.waveshare.com/product/ov9281-1mp-usb-camera-a.htm) | Quest 3S from [$299 at launch](https://www.androidcentral.com/gaming/virtual-reality/meta-quest-3s), later [$349.99](https://www.meta.com/quest/quest-3s/); plus a network adapter |
| Weight | cameras about [18 g each](https://www.waveshare.com/product/ov9281-1mp-usb-camera-a.htm); board, case and mount not weighed | [514 g](https://www.androidcentral.com/gaming/virtual-reality/meta-quest-3s) with its strap, before the mount |
| Power | from the robot. [3.3 W idle, 7.3 W under load](https://shop.zimaspace.com/blogs/zima-campaign-hub/orange-pi-5-review) for the board in one review | own 4,325 mAh battery. The project prefers a USB battery bank to robot power |
| Setup | calibrate the cameras, the pair and the IMU | no calibration of cameras; walk the field to map it |


## QuestNav's AprilTag code against ours

QuestNav's tag code is open (MIT), so we ran it: its estimator, compiled from commit `0ae59a71`
(2026-12-22, newer than its last release), and PoseLib with its settings. All 49 of QuestNav's own tests
of the estimator pass in this build. The headset's tracking is Meta's and closed, so both got **our VIO's motion**. This
compares how the two use tags, and says nothing about a headset.

101 simulated matches, everyone told the start 5 cm and about 1.5° off. The even-numbered versions of
each scenario chose the settings; these are the other 53. Horizontal RMS error on the field, cm, one
camera for tags except in our whole system, which uses two:

| Motion | Tags | Median | 90th percentile | Worst |
|---|---|---:|---:|---:|
| **Our VIO** | **Our whole system** | **3.0** | **7.9** | 137 |
| | Our rules, outside the VIO | 5.0 | 13.3 | 263 |
| | QuestNav, tuned | 7.6 | 19.6 | 329 |
| | QuestNav, default | 11.1 | 31.0 | 331 |
| | None | 14.4 | 32.4 | 372 |

Our VIO ran with both corrections off here, and its motion had no help from tags. The worst cases are two hard matches, in which that motion itself is far off.

"Our rules" is a small filter written for this test (`our_rules` in
[questnav_tags.py](pvbench/questnav_tags.py)) that uses tags the way our VIO does, on any motion.

- **Same motion:** our rules had 0.63 times the error of QuestNav tuned (95% interval 0.55 to 0.72) and
  were better in 44 of 53 runs; 0.42 times its error at the defaults.
- **QuestNav's defaults cost it the most.** It ignores tags more than 4 m away on average, and once aligned wants three
  in one image. In 12 of 53 runs it never used a tag. Tuned means a 10 m limit, the
  most its page allows; on our VIO's motion also the "permissive" preset.
- **Why the rest differs.** On our VIO's motion, keeping the heading fixed after the first fix, as
  QuestNav does, made our rules 1.4 times worse, and ignoring lone tags 1.2 times.

What it does not show:

- **The headset's camera.** These are our global-shutter cameras' images. We expect a color
  headset camera to find fewer tags at speed, but have not measured it.
- **Real tags.** Nothing here ran on real images yet. PennCOSYVIO would allow it, for the same-motion test.

Repeat it with the commands at the top of [questnav_tags.py](pvbench/questnav_tags.py). Data:
[questnav_tags.csv](benchmarks/questnav_tags.csv).

## Reproduce

The Duke runs: `Datasets.zip` (5.5 GB) from the study's project page, then the commands at the top of
[duke.py](pvbench/duke.py). BASALT was run separately, with the same calibration and IMU noise.

Data: [questnav_duke.csv](benchmarks/questnav_duke.csv). To compare on a robot, record a headset's poses
next to a [recording of our cameras](../../vio-jni/README.md#recording-on-the-robot).
