# QuestNav against our VIO (2026-12-28)

**The QuestNav side is modeled, not measured.** We have no headset. The model adds errors of the sizes
people have published to the true motion of our test recordings, so its results are only as good as
those reports, and they are thin: nobody has published drift over meters, latency, or how often
tracking is lost.

What the comparison supports:

- **Open space, nothing going wrong: a headset that performs as reported would beat our VIO without
  tags.** 1.4 cm against 10.3 cm on EuRoC on average (6.4 cm in our median run), 1.6 cm against
  2.0 cm in TUM-VI's rooms. Our VIO should not be chosen over QuestNav for its odometry accuracy.
- **Cameras covered: our VIO is known to carry on.** One second of black images left it 4.7 cm off,
  against 3.6 cm over the same stretch uncovered. What a headset does is not published. By our
  assumptions it is either right again at once or off by the distance it missed, 1.2 m.
- **Impacts: no verdict.** In 10 simulated matches with ramming, ours was 0.18 m off. A headset would be
  anywhere from 0.01 m to 0.59 m off, depending on whether a hit makes it lose its place, which nobody
  has published.
- **Reliability matters more than these centimeters, and it can't be compared yet.** Several teams
  reported lost poses or lost connections, but not how often. Our own system hasn't been on a robot. A
  test with a real headset next to our cameras would settle more than further modeling.

## What has been published

| | Figure | Kind | Source |
|---|---|---|---|
| Position, small volume | 2.3-3.2 mm RMS (Quest 2), 3.1-5.3 mm (Quest Pro), head motion within 0.13 m³ | measured | [arXiv 2412.06116](https://arxiv.org/html/2412.06116v1) |
| | 0.6 mm RMS (Quest 3), 20 cm moves at 40 mm/s, good light; reference good to about 0.55 mm | measured | [Sensors 2026](https://pmc.ncbi.nlm.nih.gov/articles/PMC13119968/) |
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

The simulated matches (`devTools/sim`, library v3): the 112 runs our VIO is scored on without tags in
[BENCHMARKS.md](BENCHMARKS.md#simulated-frc-matches). In the 10 hard ones, opponents ram the robot. Our
VIO was run on the rendered images; the headset is modeled from the true motion. RMS position error
after an SE(3) alignment, without tags; modeled figures are the median of 20 random draws per run:

| System | | Median, 112 runs | 90th percentile | Median, 10 hard runs | Ours better in | Of the hard runs |
|---|---|---:|---:|---:|---:|---:|
| Ours (VIO) | measured in simulation | 0.089 m | 0.275 m | 0.178 m | | |
| QuestNav, reported, impacts do nothing | modeled | 0.011 m | 0.012 m | 0.011 m | 0 | 0 |
| QuestNav, reported, finds its place again | modeled | 0.016 m | 0.253 m | 0.156 m | 33 | 4 |
| QuestNav, reported, goes on from where it stood | modeled | 0.037 m | 0.801 m | 0.586 m | 51 | 9 |

In the last two rows, every speed change above 1 m/s within 0.1 s loses tracking for 0.5 s, during which
the position stands still. **Both numbers are assumed, and the first one decides the outcome.** Over the
10 hard runs (5 draws each), against our 0.178 m:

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

To repeat it (`benchmarks/questnav_simulation.csv`, about 90 s; it needs only the ground truth):

```
python -m pvbench.questnav library D:/frc-sim-library/v3 --out results/questnav
```

## Everything else

| | Ours | QuestNav |
|---|---|---|
| Latency | 9 to 14 ms from capture to result, on a desktop; 22 to 29 ms of computing estimated for an Orange Pi 5 ([ABLATION.md](ABLATION.md)). Not measured on the board | not published |
| Cost | about $300 by [one forum estimate](https://www.chiefdelphi.com/t/is-it-worth-the-time-price-to-invest-in-questnav/498951): Orange Pi 5 $100, two cameras $100 each. Bare OV9281 modules [cost less](https://www.waveshare.com/product/ov9281-1mp-usb-camera-a.htm) | Quest 3S from [$299 at launch](https://www.androidcentral.com/gaming/virtual-reality/meta-quest-3s), later [$349.99](https://www.meta.com/quest/quest-3s/); plus a network adapter |
| Weight | cameras about [18 g each](https://www.waveshare.com/product/ov9281-1mp-usb-camera-a.htm); board, case and mount not weighed | [514 g](https://www.androidcentral.com/gaming/virtual-reality/meta-quest-3s) with its strap, before the mount |
| Power | from the robot. [3.3 W idle, 7.3 W under load](https://shop.zimaspace.com/blogs/zima-campaign-hub/orange-pi-5-review) for the board in one review | own 4,325 mAh battery. The project prefers a USB battery bank to robot power |
| Setup | calibrate the cameras, the pair and the IMU | no calibration of cameras; walk the field to map it |
| AprilTags | fused in the estimator, tested on real tags (PennCOSYVIO, 0.14 m) | in recent versions, about 7 cm on a bench |

The two AprilTag figures were not taken under the same conditions and cannot be ranked.

## Reproduce

```
python -m pvbench.questnav compare --euroc F:/vio-data/euroc --tumvi F:/vio-data/tumvi --penn F:/vio-data/penncosyvio --out results/questnav
```

Data: [questnav.csv](benchmarks/questnav.csv), [questnav_blackout.csv](benchmarks/questnav_blackout.csv).
Our runs use the defaults with 10 times the IMU noise and two threads, so PennCOSYVIO differs slightly
from BENCHMARKS.md (0.950 m there). To replace the model with measurements, record a headset's poses on
a robot next to a [recording of our cameras](../../vio-jni/README.md#recording-on-the-robot).
