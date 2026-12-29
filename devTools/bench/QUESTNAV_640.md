# QuestNav against our VIO at the new default size (2026-12-29)

**The headset is still more accurate.** On the only recordings with a real Quest 3, it was ahead of our VIO in
all 16 runs: 2.6 cm against 8.8 cm in the median. Tracking at 640 pixels wide, our new default, helps on
the drone recordings but not enough to change that.

This repeats the QuestNav comparison of 2026-12-28 with the VIO on `main` at c8243509. It uses that
comparison's scoring and its model of a headset, from the branch `that-otter-nav`, and belongs in
`QUESTNAV.md` once that branch is merged. The simulated matches with impacts were not run again.

## A real Quest 3 and our VIO on the same walks

[Duke's headset study](https://arxiv.org/abs/2508.08642), scene 1: a person walking in a room with the headsets
and a RealSense D435i on one helmet. RMS position error in cm; 50 and 75 are the slower and faster runs.

| Run | Quest 3 | Vision Pro | Ours (VIO) | Ours, started right |
|---|---:|---:|---:|---:|
| Inspecting, bare walls, 50 | 2.7 | 2.8 | 13.5 | 4.6 |
| Inspecting, bare walls, 75 | 2.4 | 2.1 | 3.8 | 3.3 |
| Inspecting, textured walls, 50 | 2.1 | 1.6 | 2.9 | 2.9 |
| Inspecting, textured walls, 75 | 2.0 | 1.5 | 4.3 | 3.0 |
| Patrolling, bare walls, 50 | 3.9 | 3.5 | 10.9 | 8.0 |
| Patrolling, bare walls, 75 | 4.2 | 3.4 | 10.3 | 11.6 |
| Patrolling, textured walls, 50 | 3.9 | 3.8 | 42.2 | 9.1 |
| Patrolling, textured walls, 75 | 3.1 | 3.1 | 11.6 | 8.8 |
| Turning, bare walls, 50 | 1.5 | 1.3 | 3.7 | 3.6 |
| Turning, bare walls, 75 | 1.4 | 1.1 | 10.3 | 5.4 |
| Turning, textured walls, 50 | 1.4 | 0.8 | 14.1 | 2.9 |
| Turning, textured walls, 75 | 1.7 | 0.9 | 24.3 | 4.3 |
| Sidestepping, bare walls, 50 | 3.6 | 4.2 | 6.9 | 6.5 |
| Sidestepping, bare walls, 75 | 3.5 | 3.9 | 7.2 | 7.9 |
| Sidestepping, textured walls, 50 | 2.7 | 3.3 | 4.0 | 4.0 |
| Sidestepping, textured walls, 75 | 2.4 | 2.6 | 6.0 | 5.1 |
| **Median** | **2.6** | **2.7** | **8.8** | **4.8** |
| Mean | 2.7 | 2.5 | 11.0 | 5.7 |

- **Little has changed since the last comparison** (median 8.6, mean 12.0 cm). These images are 640 wide
  already, so the new default does nothing here. What differs is the rest of the VIO.
- **"Started right"** gives our VIO the true pose and speed at the start, because these recordings begin in
  motion and it expects to start at rest, as a robot does. That cannot be had in practice.
- **It is not a robot:** no driving speeds, impacts, vibration or AprilTags. The D435i's lenses are only 5 cm
  apart, which costs our VIO accuracy.

## The other recordings, without tags

Mean RMS position error after an SE(3) alignment. **The headset is modeled** from published figures; it was
never on these recordings. "Room" is the error measured on the Duke walks and the most realistic case.

| System | | EuRoC (11) | TUM-VI rooms (6) | PennCOSYVIO (4) |
|---|---|---:|---:|---:|
| Ours, 640 wide (default) | measured | 0.070 m | 0.021 m | 0.902 m |
| Ours, full size | measured | 0.106 m | 0.021 m | 0.997 m |
| QuestNav, room | modeled | 0.026 m | 0.026 m | 0.026 m |
| QuestNav, room, stamps 30 ms off | modeled | 0.036 m | 0.036 m | 0.047 m |
| QuestNav, reported | modeled | 0.014 m | 0.016 m | 0.016 m |
| QuestNav, claimed | modeled | 0.005 m | 0.005 m | 0.005 m |

- **EuRoC:** the room case is ahead in all 11. The gain from 640 comes from two flights, V2_01 (0.127 to
  0.055 m) and V2_03 (0.521 to 0.198 m); the mean of the other nine is 0.058 m either way.
- **TUM-VI:** ours is ahead of the room case in 5 of 6. The images are 512 wide, so the size setting does
  nothing.
- **PennCOSYVIO:** ignore the modeled values. The model gives the same error on any recording, and nothing
  published covers 150 m from outdoors into a building.

## Both cameras covered

EuRoC, three moments in each of the 11 flights, 640 wide. Position error picked up since just before, median
(90th percentile). What a headset does then is **assumed**: its position stands still until 0.5 s after the
images return.

| Black for | | Worst while black | 1 s after |
|---|---|---:|---:|
| 0.5 s | Ours | 0.020 m (0.039) | 0.033 m (0.075) |
| | QuestNav, finds its place again | 0.37 m (0.71) | 0.014 m (0.015) |
| | QuestNav, goes on from where it stood | 0.37 m (0.71) | 0.70 m (1.25) |
| 1 s | Ours | 0.047 m (0.095) | 0.047 m (0.087) |
| | QuestNav, finds its place again | 0.70 m (1.25) | 0.013 m (0.014) |
| | QuestNav, goes on from where it stood | 0.70 m (1.25) | 1.15 m (1.73) |
| 2 s | Ours | 0.128 m (0.280) | 0.079 m (0.144) |
| | QuestNav, finds its place again | 1.41 m (2.45) | 0.013 m (0.016) |
| | QuestNav, goes on from where it stood | 1.41 m (2.45) | 1.47 m (3.24) |

Ours at 640 carries on as well as at full size before (0.051 m worst and 0.047 m after, for 1 s).

## Repeat it

Data: [whole recordings](benchmarks/questnav_640.csv), [covered cameras](benchmarks/questnav_640_blackout.csv),
[Duke](benchmarks/questnav_640_duke.csv). With the code of `that-otter-nav`, run `python -m pvbench.questnav compare`
and `python -m pvbench.duke` as their help says. For 640 wide, `--tracking-width 640` has to be added to the
`vioReplay` command in `_vio` of `pvbench/questnav.py`; `vioReplay` tracks at full size by default. The Duke
recordings are `Datasets.zip` (5.2 GB) in the folder linked by the
[study's repository](https://github.com/Duke-I3T-Lab/XR_Tracking_Evaluation).
