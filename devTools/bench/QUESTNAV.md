# QuestNav against our VIO (2026-12-28)

**On the only recordings that let us compare directly, a Quest 3 was more accurate than our VIO in all
16 runs:** 2.6 cm against 7.2 cm in the median. We have no headset; the recordings are from
[a study at Duke](https://arxiv.org/abs/2508.08642) and show a person walking in a room, not a robot.
Everything on robots, impacts and covered cameras below is still **modeled, not measured**.

What the comparison supports:

- **For odometry accuracy alone, a headset is the better choice.** Part of our gap on the Duke runs comes
  from their start in motion, which our VIO handles less well than a start at rest. Started right, it was at 4.7 cm, still behind
  in all 16. The camera there is also weaker than the one we recommend
  ([below](#a-real-quest-3-on-the-same-runs)).
- **Cameras covered: our VIO is known to carry on.** One second of black images left it 4.7 cm off,
  against 3.6 cm over the same stretch uncovered. What a headset does is not published. By our
  assumptions it is either right again at once or off by the distance it missed, 1.2 m.
- **Impacts: no verdict.** In 10 simulated matches with ramming, ours was 0.18 m off. A headset would be
  anywhere from 0.02 m to 0.59 m off, depending on whether a hit makes it lose its place, which nobody
  has published.
- **AprilTags: our way of using them is better, but QuestNav as a whole may still be ahead.** We ran
  QuestNav's own tag code on our simulated matches. On the same motion ours was 1.8 times as accurate. With
  motion as good as a headset's (modeled), QuestNav equaled our whole system at its default settings and
  beat it when tuned ([below](#questnavs-apriltag-code-against-ours)).
- **Reliability matters more than these centimeters, and it can't be compared yet.** Several teams
  reported lost poses or lost connections, but not how often. Our own system hasn't been on a robot. A
  test with a real headset next to our cameras would settle more than further modeling.

## A real Quest 3 on the same runs

The study put a Quest 3, a Vision Pro and a RealSense D435i on one helmet, under motion capture. We ran
our VIO on the D435i's images and IMU, with the settings used everywhere else here, and scored the
headsets' own logs the same way. Scene 1: 16 runs of 16 to 36 s. RMS position error in cm;
50 and 75 are the study's slower and faster runs:

| Run | Quest 3 | Vision Pro | BASALT, same camera | Ours (VIO) | Ours, started right |
|---|---:|---:|---:|---:|---:|
| Inspecting, bare walls, 50 | 2.7 | 2.8 | 5.6 | 8.4 | 4.4 |
| Inspecting, bare walls, 75 | 2.4 | 2.1 | 4.5 | 3.6 | 3.4 |
| Inspecting, textured walls, 50 | 2.1 | 1.6 | 3.6 | 2.9 | 2.6 |
| Inspecting, textured walls, 75 | 2.0 | 1.5 | 4.7 | 3.0 | 3.2 |
| Patrolling, bare walls, 50 | 3.9 | 3.5 | 11.2 | 17.3 | 8.9 |
| Patrolling, bare walls, 75 | 4.2 | 3.4 | 10.7 | 10.7 | 11.5 |
| Patrolling, textured walls, 50 | 3.9 | 3.8 | 15.2 | 20.9 | 9.7 |
| Patrolling, textured walls, 75 | 3.1 | 3.1 | 18.0 | 9.5 | 7.8 |
| Turning, bare walls, 50 | 1.5 | 1.3 | 2.8 | 3.6 | 3.8 |
| Turning, bare walls, 75 | 1.4 | 1.1 | 2.6 | 12.7 | 5.0 |
| Turning, textured walls, 50 | 1.4 | 0.8 | 2.9 | 2.8 | 2.5 |
| Turning, textured walls, 75 | 1.7 | 0.9 | diverged | 3.7 | 4.2 |
| Sidestepping, bare walls, 50 | 3.6 | 4.2 | 5.8 | 7.0 | 6.8 |
| Sidestepping, bare walls, 75 | 3.5 | 3.9 | 4.6 | 7.4 | 7.8 |
| Sidestepping, textured walls, 50 | 2.7 | 3.3 | 3.9 | 4.0 | 4.2 |
| Sidestepping, textured walls, 75 | 2.4 | 2.6 | 7.1 | 15.5 | 5.2 |
| **Median** | **2.6** | **2.7** | **5.1** | **7.2** | **4.7** |
| Mean | 2.7 | 2.5 | n/a | 8.3 | 5.7 |

- **BASALT** ran on the same images, as a check on them. One run diverged. In the median it was
  better than ours (5.1 cm) but still twice as far off as the headsets, so a good part of the gap comes with this camera: two narrow
  lenses 5 cm apart. In our [placement study](../placement/README.md) 6 cm gave 1.7 times the error of
  20 cm. The Quest 3 sees far more of the room.
- **The start.** The recordings begin with the head already moving; our VIO expects to start at rest, as a
  robot does. The last column gives it the true pose and speed at the start and nothing after. That
  cannot be had in practice; it shows what the start costs. Our VIO now notices such a start and trusts
  its first idea of "down" less, which took it from 8.6 to 7.2 cm in the median and from 49 to 21 cm in the
  worst run; "Sidestepping, textured walls, 75" got worse (6.4 to 15.5 cm). These runs were looked at while the change was made, so
  they are not an independent check of it. Starts at rest are unchanged. On a robot it also knows how the camera is mounted, which helps
  more ([PHASE3_STATUS.md](../../vio-core/PHASE3_STATUS.md#starting-while-moving)).
- **The headsets are probably better than 2.6 cm.** Their errors resemble each other (correlation 0.5 on
  average, above 0.7 in 9 runs), although they share no parts, and nearly everything fits the
  motion capture better when made 2 to 3% larger. Both point to an error in the reference. With the
  scale fitted too, the Quest 3 is at 1.5 cm and ours at 4.6 cm, or 4.0 cm started right.
- **The study's own figure** for the Quest 3 is 4.5 cm. It scores differently, so the two are not to be mixed.
- **In the headset's favor:** it had been on for about 20 s before the scored part and may have mapped the
  room. **In every system's favor:** a time offset per run and a lever arm per device were fitted to the
  truth, because neither is published.
- **Not covered:** driving speeds, impacts, a field's size, a robot's vibration, AprilTags.

## What has been published

| | Figure | Kind | Source |
|---|---|---|---|
| Position, small volume | 2.3-3.2 mm RMS (Quest 2), 3.1-5.3 mm (Quest Pro), head motion within 0.13 m³ | measured | [arXiv 2412.06116](https://arxiv.org/html/2412.06116v1) |
| | 0.6 mm RMS (Quest 3), 20 cm moves at 40 mm/s, good light; reference good to about 0.55 mm | measured | [Sensors 2026](https://pmc.ncbi.nlm.nih.gov/articles/PMC13119968/) |
| Position, in a room | 4.5 cm (Quest 3), a person walking and turning, by the study's scoring; 2.7 cm by ours ([above](#a-real-quest-3-on-the-same-runs)) | measured | [arXiv 2508.08642](https://arxiv.org/abs/2508.08642) |
| Position, on a field | "sub-centimeter", no method given | claimed | [questnav.gg](https://questnav.gg/) |
| Position with AprilTags | within about 7 cm of hand measurements, limited by the tag survey | measured | [PR 194](https://github.com/QuestNav/QuestNav/pull/194) |
| Heading | 0.26° RMS in yaw (Quest 3), at 11°/s | measured | [Sensors 2026](https://pmc.ncbi.nlm.nih.gov/articles/PMC13119968/) |
| Jitter | ± 1 cm | reported by a team | [Chief Delphi](https://www.chiefdelphi.com/t/questnav-request-for-feedback-how-did-it-go/493969) |
| Drift | 2-4 cm in a trial of AprilTag anchors, distance not given | reported by the project | [Chief Delphi](https://www.chiefdelphi.com/t/is-it-worth-the-time-price-to-invest-in-questnav/498951) |
| | none noticed in half an hour of driving | reported by the project | [Chief Delphi, page 3](https://www.chiefdelphi.com/t/questnav-the-best-robot-pose-tracking-system-in-frc/476083?page=3) |
| Update rate | 72 or 90 Hz, up to 120 Hz | claimed | [Chief Delphi, page 10](https://www.chiefdelphi.com/t/questnav-the-best-robot-pose-tracking-system-in-frc/476083?page=10) |
| Latency | none; the project said it could not share figures | | [Chief Delphi, page 6](https://www.chiefdelphi.com/t/questnav-the-best-robot-pose-tracking-system-in-frc/476083?page=6) |
| Gaps between updates | sometimes over 30 ms | reported by a team | [Chief Delphi](https://www.chiefdelphi.com/t/questnav-request-for-feedback-how-did-it-go/493969) |

How it fails, from the same threads; nobody says how often:

- **Some cameras covered:** little happens. A Quest Pro stayed at 5.6 to 6.1 mm RMS with two or three of
  its five cameras covered, against 3.1 mm with none
  ([arXiv 2412.06116](https://arxiv.org/html/2412.06116v1)). All of them covered: nothing published.
- **Impacts:** at high speed they make it lose the points it tracks, and it recovers "quickly", with no
  time given ([page 3](https://www.chiefdelphi.com/t/questnav-the-best-robot-pose-tracking-system-in-frc/476083?page=3)).
- **Jumps:** one team's pose shot across the field in matches, after mapping only half of it, and they
  stopped using it ([page 2](https://www.chiefdelphi.com/t/questnav-request-for-feedback-how-did-it-go/493969?page=2)).
  Other teams saw no jumps, one with more than 16 people on the field.
- **Connection:** the most frequent complaint in spring 2025: no reconnection after a power cycle, or a
  pause of a second or more at the start of autonomous. Releases up to v0.9.0 addressed this, and a
  team reported a clear improvement.
- **Darkness, blank walls, vibration, fast turns:** nothing found.

QuestNav has since been given an estimator that keeps its place on the field through a recentering and
holds the pose after an implausible jump ([PR 197](https://github.com/QuestNav/QuestNav/pull/197)). Its
description says fast motion and covered cameras were still to be tested on a robot. The model does not
include it.

## The model

[questnav.yaml](pvbench/questnav.yaml) has every parameter with its source, and marks the assumed ones.

| Case | Errors |
|---|---|
| claimed | Slowly varying: 5 mm and 0.26° (1 sigma). This takes the small-volume studies to hold over a whole field, which nobody has shown |
| reported | The same, with 5 mm of jitter per axis (± 1 cm as 2 sigma) and drift that reaches 3 cm after 100 m (**the 100 m are assumed**) |
| room | Slowly varying: 2.7 cm, over about 2 s, as measured on the Duke runs. An upper bound, since it holds the motion capture's error too. **The most realistic of the three** |

"Claimed" and "reported" were set before we knew of the Duke study, and it does not support them: the
headset was 2 to 5 times further off than they say.

**When the cameras are covered** (all assumed): the position stands still until 0.5 s after the images
return. Then the headset either finds its place again from its map, or goes on from where it stood.
These are the best and worst ends of what teams describe. A headset may also coast on its IMU for a
moment, which would be better than standing still.

## Accuracy without tags

RMS position error after an SE(3) alignment, as in [BENCHMARKS.md](BENCHMARKS.md), averaged over the
sequences. Modeled figures are the median of 20 random draws per sequence.

| System | | EuRoC (11) | TUM-VI rooms (6) | PennCOSYVIO (4) |
|---|---|---:|---:|---:|
| Ours (VIO) | measured | 0.103 m | 0.020 m | 0.994 m |
| QuestNav, claimed | modeled | 0.005 m | 0.005 m | 0.005 m |
| QuestNav, reported | modeled | 0.014 m | 0.016 m | 0.016 m |
| QuestNav, reported, stamps 10 ms off | modeled | 0.016 m | 0.018 m | 0.021 m |
| QuestNav, reported, stamps 30 ms off | modeled | 0.028 m | 0.029 m | 0.043 m |

- **With the room case** the QuestNav figures would be about 2.5 cm in every column, since the model does not
  depend on the scene. That is still well ahead of ours on EuRoC, but **no better than ours in TUM-VI's
  rooms** (2.0 cm). It was not run on these recordings.
- **EuRoC's mean** is pulled up by V2_03 (0.49 m), a dark and violent flight. The model knows nothing of
  darkness or violence, so it cannot do badly there, whatever a headset would do.
- **PennCOSYVIO** is 150 m of walking from outdoors into a glass building. No published figure covers
  anything like it, so ignore the modeled values in that column. Its ground truth is only good to
  about 10 cm.
- **Stamps:** QuestNav's latency is unknown, but only the part its timestamps get wrong matters: it
  costs speed times time, 9 cm at 3 m/s for 30 ms.

## Both cameras covered

EuRoC, three moments in each of the 11 sequences. Our VIO was run on black images; the headset is
modeled. Position error picked up from just before, median (90th percentile):

| Black for | Moved meanwhile | | Worst while black | 1 s after |
|---|---:|---|---:|---:|
| 0.5 s | 0.35 m | Ours (VIO) | 0.022 m (0.038) | 0.032 m (0.061) |
| | | Ours, not covered | 0.013 m (0.031) | 0.031 m (0.050) |
| | | QuestNav, finds its place again | 0.37 m (0.60) | 0.014 m (0.015) |
| | | QuestNav, goes on from where it stood | 0.37 m (0.60) | 0.70 m (1.17) |
| 1 s | 0.79 m | Ours (VIO) | 0.051 m (0.099) | 0.047 m (0.081) |
| | | Ours, not covered | 0.024 m (0.046) | 0.036 m (0.068) |
| | | QuestNav, finds its place again | 0.70 m (1.16) | 0.013 m (0.014) |
| | | QuestNav, goes on from where it stood | 0.70 m (1.16) | 1.15 m (1.67) |
| 2 s | 1.59 m | Ours (VIO) | 0.132 m (0.287) | 0.080 m (0.130) |
| | | Ours, not covered | 0.037 m (0.071) | 0.045 m (0.087) |
| | | QuestNav, finds its place again | 1.41 m (2.25) | 0.013 m (0.015) |
| | | QuestNav, goes on from where it stood | 1.41 m (2.25) | 1.47 m (3.14) |

Ours can carry on because the IMU bridges the gap: its worst case 1 s after was 0.56 m, in V2_03. The
QuestNav rows follow directly from the assumptions above. They show what an outage would cost, not what
one does cost. A robot with wheel odometry would use that meanwhile, in both cases.

## Impacts

The simulated matches (`devTools/sim`, library v3), measured in the first round of 2026-12-25: the 112 runs our VIO is scored on without tags in
[BENCHMARKS.md](BENCHMARKS.md#simulated-frc-matches). In the 10 hard ones, opponents ram the robot. Our
VIO was run on the rendered images; the headset is modeled from the true motion. RMS position error
after an SE(3) alignment, without tags; modeled figures are the median of 20 random draws per run:

| System | | Median, 112 runs | 90th percentile | Median, 10 hard runs | Ours better in | Of the hard runs |
|---|---|---:|---:|---:|---:|---:|
| Ours (VIO) | measured in simulation | 0.089 m | 0.275 m | 0.178 m | | |
| QuestNav, reported, impacts do nothing | modeled | 0.011 m | 0.012 m | 0.011 m | 0 | 0 |
| QuestNav, room, impacts do nothing | modeled | 0.020 m | 0.024 m | 0.022 m | 0 | 0 |
| QuestNav, room, finds its place again | modeled | 0.027 m | 0.253 m | 0.157 m | 34 | 4 |
| QuestNav, room, goes on from where it stood | modeled | 0.045 m | 0.801 m | 0.587 m | 51 | 9 |
| QuestNav, reported, finds its place again | modeled | 0.016 m | 0.253 m | 0.156 m | 33 | 4 |
| QuestNav, reported, goes on from where it stood | modeled | 0.037 m | 0.801 m | 0.586 m | 51 | 9 |

In the rows where it loses its place or finds it again, every speed change above 1 m/s within 0.1 s loses tracking for 0.5 s, during which
the position stands still. **Both numbers are assumed, and the first one decides the outcome.** Over the
10 hard runs (reported case, 5 draws each), against our 0.178 m:

| Speed change that loses tracking | Runs with one, of 112 | Finds its place again | Ours better in | Goes on from where it stood | Ours better in |
|---:|---:|---:|---:|---:|---:|
| 1 m/s | 56 | 0.156 m | 4 of 10 | 0.586 m | 9 of 10 |
| 1.5 m/s | 22 | 0.069 m | 2 of 10 | 0.342 m | 7 of 10 |
| 2 m/s | 11 | 0.032 m | 1 of 10 | 0.104 m | 4 of 10 |
| 3 m/s | 1 | 0.011 m | 0 of 10 | 0.011 m | 1 of 10 |

- **What it shows:** ours is ahead in most hard matches only if a hit makes the headset lose both
  tracking and its place, at 1.5 m/s or less. A headset that shrugs off hits, or finds its place again,
  is as good or better. Which of these a real one does is not published.
- **How hard the hits are:** 47 contacts, closing at 3.6 m/s in the median and 5.6 m/s at most, 5 of them
  above 5 m/s. The robot's own speed changes by less, 3.3 m/s at most, because two robots of equal mass
  share the blow. FRC robots can close at 5 to 6 m/s, so the top of that range is thinly covered, and a
  hit against a fixed wall at that speed is not covered at all.
- **Not modeled:** the shaking and the blurred images of a hit reach our VIO through the simulation, but
  the headset only through the assumed threshold.

To repeat it (`benchmarks/questnav_simulation.csv`, about 30 s; it needs only the ground truth):

```
python -m pvbench.questnav library D:/frc-sim-library/v3 --out results/questnav
```

## Everything else

| | Ours | QuestNav |
|---|---|---|
| Latency | 9 to 14 ms from capture to result, on a desktop; 9 to 19 ms of computing estimated for an Orange Pi 5 ([SPEED.md](SPEED.md#estimate-for-the-orange-pi-5-2026-12-31)). Not measured on the board | not published |
| Cost | about $300 by [one forum estimate](https://www.chiefdelphi.com/t/is-it-worth-the-time-price-to-invest-in-questnav/498951): Orange Pi 5 $100, two cameras $100 each. Bare OV9281 modules [cost less](https://www.waveshare.com/product/ov9281-1mp-usb-camera-a.htm) | Quest 3S from [$299 at launch](https://www.androidcentral.com/gaming/virtual-reality/meta-quest-3s), later [$349.99](https://www.meta.com/quest/quest-3s/); plus a network adapter |
| Weight | cameras about [18 g each](https://www.waveshare.com/product/ov9281-1mp-usb-camera-a.htm); board, case and mount not weighed | [514 g](https://www.androidcentral.com/gaming/virtual-reality/meta-quest-3s) with its strap, before the mount |
| Power | from the robot. [3.3 W idle, 7.3 W under load](https://shop.zimaspace.com/blogs/zima-campaign-hub/orange-pi-5-review) for the board in one review | own 4,325 mAh battery. The project prefers a USB battery bank to robot power |
| Setup | calibrate the cameras, the pair and the IMU | no calibration of cameras; walk the field to map it |
| AprilTags | fused in the estimator, tested on real tags (PennCOSYVIO, 0.14 m) | in recent versions, about 7 cm on a bench |

The two AprilTag figures were not taken under the same conditions and cannot be ranked. For the same
conditions, see the next section.

## QuestNav's AprilTag code against ours

QuestNav's tag code is open (MIT), so we ran it: its estimator, compiled from commit `0ae59a71`
(2026-12-22, newer than its last release), and PoseLib with its settings. All 49 of QuestNav's own tests
of the estimator pass in this build. The headset's tracking is Meta's and closed, so the motion fed to it is
either our VIO's, or a **model** of a headset's (the "reported" and "room" cases above).

101 simulated matches, everyone told the start 5 cm and about 1.5° off. The even-numbered versions of
each scenario chose the settings; these are the other 53. Horizontal RMS error on the field, cm, one
camera for tags except in our whole system, which uses two:

| Motion | Tags | Median | 90th percentile | Worst |
|---|---|---:|---:|---:|
| **Our VIO** | **Our whole system** | **4.9** | **14.4** | 95 |
| | Our rules, outside the VIO | 5.2 | 12.7 | 68 |
| | QuestNav, tuned | 8.9 | 23.1 | 207 |
| | QuestNav, default | 15.7 | 36.1 | 198 |
| | None | 16.3 | 38.6 | 390 |
| **Headset, modeled as "reported"** | Our rules | 2.8 | 4.4 | 6 |
| | QuestNav, tuned | 2.5 | 11.2 | 30 |
| | QuestNav, default | 5.1 | 18.0 | 33 |
| | None | 8.0 | 17.0 | 41 |
| **Headset, modeled as "room"** | Our rules | 2.8 | 5.3 | 11 |
| | QuestNav, tuned | 2.8 | 11.2 | 30 |
| | QuestNav, default | 5.0 | 17.3 | 34 |
| | None | 8.6 | 15.9 | 39 |

"Our rules" is a small filter written for this test (`our_rules` in
[questnav_tags.py](pvbench/questnav_tags.py)) that uses tags the way our VIO does, on any motion.

- **Same motion:** our rules had 0.55 times the error of QuestNav tuned (95% interval 0.47 to 0.63) and
  were better in 46 of 53 runs; 0.36 times its error at the defaults.
- **Whole systems:** with modeled headset motion, QuestNav was level with ours at its defaults (1.0 to 1.1 times our error,
  interval 0.8 to 1.45) and had 0.55 to 0.7 times our error when tuned. The better motion outweighs the weaker
  use of tags.
- **Headset motion with our rules** had half our error. Against tuned QuestNav on the same motion the
  median is no better; what improves is the bad runs, from 11 to about 5 cm at the 90th percentile.
- **QuestNav's defaults cost it the most.** It ignores tags more than 4 m away on average, and once aligned wants three
  in one image. In 12 or 13 of 53 runs it never used a tag. Tuned means a 10 m limit, the
  most its page allows; on our VIO's motion also the "permissive" preset.
- **Why the rest differs.** On our VIO's motion, keeping the heading fixed after the first fix, as
  QuestNav does, made our rules 1.9 times worse, and ignoring lone tags 1.4 times. On headset motion,
  whose heading hardly drifts, they mattered little: 0.97 to 1.25 times, and 1.0 to 1.1 times. Lone tags
  still decide the worst runs, 30 cm without them against 6 to 12 cm.

What it does not show:

- **A real headset.** The model has no lost tracking after impacts and no unknown delay. If either happens
  often, QuestNav is worse than here.
- **The headset's camera.** These are our global-shutter cameras' images. We expect a color
  headset camera to find fewer tags at speed, but have not measured it.
- **Real tags.** Nothing here ran on real images yet. PennCOSYVIO would allow it, for the same-motion test.

Repeat it with the commands at the top of [questnav_tags.py](pvbench/questnav_tags.py). Data:
[questnav_tags.csv](benchmarks/questnav_tags.csv).

## Reproduce

```
python -m pvbench.questnav compare --euroc F:/vio-data/euroc --tumvi F:/vio-data/tumvi --penn F:/vio-data/penncosyvio --out results/questnav
```

The Duke runs: `Datasets.zip` (5.5 GB) from the study's project page, then the commands at the top of
[duke.py](pvbench/duke.py). BASALT was run separately, with the same calibration and IMU noise.

Data: [questnav_duke.csv](benchmarks/questnav_duke.csv), [questnav.csv](benchmarks/questnav.csv), [questnav_blackout.csv](benchmarks/questnav_blackout.csv).
Our runs use the defaults with 10 times the IMU noise and two threads, so PennCOSYVIO differs slightly
from BENCHMARKS.md (0.950 m there). To replace the model with measurements, record a headset's poses on
a robot next to a [recording of our cameras](../../vio-jni/README.md#recording-on-the-robot).
