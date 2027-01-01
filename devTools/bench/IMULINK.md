# From the IMU to the coprocessor: CAN or NetworkTables

Would VIO be more accurate if the coprocessor read the IMU directly over CAN, instead of getting its readings from robot
code over NetworkTables? The user guide has the [advice](../../docs/source/docs/vio/imu.md); this is the evidence.

**In short:** no, if robot code sends the readings from a `Notifier`. From `TimedRobot.addPeriodic`, which the user guide
recommended until now, 30 to 43 % of the readings are never sent, and the error grows by 23 to 80 % without tags.

## Results

39 simulated drives, the first three of each scenario of the [library](../sim/README.md), 36 of them with tags. A simulated
Pigeon 2 gives 200 readings a second. Our VIO has its default settings. The change is the mean over drives, with its 95 % range.

| No tags | Readings that arrive | Median error (cm) | 90th percentile (cm) | Lost | Against CAN |
|---|---:|---:|---:|---:|---:|
| Exact times, nothing missing | 100 % | 4.0 | 8.8 | 0 | 1.00 (0.99 to 1.00) |
| CAN | 100 % | 4.0 | 8.8 | 0 | |
| **NetworkTables, `Notifier`** | 95 % | 3.9 | 8.8 | 0 | 1.00 (0.98 to 1.02) |
| NetworkTables, `addPeriodic`, fast main loop | 70 % | 4.1 | 15.6 | 0 | 1.23 (1.08 to 1.41) |
| The same, with the time of reading the IMU | 69 % | 5.1 | 20.1 | 0 | 1.38 (1.17 to 1.65) |
| NetworkTables, `addPeriodic`, slow main loop | 57 % | 5.5 | 36.1 | 1 | 1.80 (1.37 to 2.42) |
| The same, with the time of reading the IMU | 62 % | 5.6 | 46.1 | 0 | 1.90 (1.45 to 2.57) |

| With tags | Median error (cm) | 90th percentile (cm) | Against CAN |
|---|---:|---:|---:|
| CAN | 2.3 | 3.8 | |
| **NetworkTables, `Notifier`** | 2.4 | 3.8 | 1.01 (0.99 to 1.02) |
| NetworkTables, `addPeriodic`, fast main loop | 2.5 | 5.3 | 1.10 (1.02 to 1.21) |
| The same, with the time of reading the IMU | 2.3 | 5.5 | 1.03 (0.93 to 1.13) |
| NetworkTables, `addPeriodic`, slow main loop | 3.2 | 11.4 | 1.45 (1.18 to 1.91) |
| The same, with the time of reading the IMU | 3.1 | 10.4 | 1.47 (1.17 to 2.02) |

With tags, the same 2 drives are lost in every row. Without tags the error is the ATE after SE(3) alignment, with tags it is
the error on the field. A drive is lost when its error passes 1 m or less than half of it is tracked. Data:
[imulink.csv](benchmarks/imulink.csv). An earlier run with other random delays came to the same conclusion.

## Why `addPeriodic` loses readings

Its callbacks run on the main loop's thread. One that is due during the loop waits, and then sends only the newest reading.
In match logs of two teams, while enabled, the main loop took:

| | Median | 99th percentile | Longer than 20 ms |
|---|---:|---:|---:|
| Fast: team 2151, 2026 | 7.1 ms | 19.4 ms | 0.9 % |
| Slow: team 1257, 2024 | 10.4 ms | 59.0 ms | 25.5 % |

## The network

Measured on a desktop computer, with NetworkTables between two processes: 200 readings a second are 12 kB/s. With the
packets' headers and replies, which are calculated, that is about 0.3 Mbit/s. They arrived after 1.1 ms in the median and 7 ms at most. An image takes longer than
that to arrive, and VIO waits for the readings that belong to it, so this delay costs no accuracy.

## Python

Python runs one thread at a time, and lets a waiting one in after 5 ms by default. Measured on a desktop computer with
Python 3.14, beside a main loop that computes for 7 or 15 ms:

| `Notifier`, every 5 ms | Readings it catches, 7 ms loop | 15 ms loop |
|---|---:|---:|
| Default | 60 % | 48 % |
| `sys.setswitchinterval(0.001)` | 86 % | 97 % |
| `sys.setswitchinterval(0.0002)` | 99 % | 100 % |

With a main loop that never rests, 0.0002 took no measurable speed from it: 99.7 % of its speed without a `Notifier`, and
99.6 % with the default. A second thread that computes for long would switch more often; that was not measured.

## Limits

- **Assumed:** a `Notifier` runs 0.3 ms late on average, a message waits 0.4 ms on average for the CAN bus, and the clocks
  agree within 0.4 ms. None of it was measured on a roboRIO. Java's garbage collection stops a `Notifier` too, and would
  not stop CAN. If the VIO page shows long gaps with a `Notifier`, CAN is worth another look.
- **Simulated** drives and IMU. Every drive ran once over each link.

## To repeat it

```
python -m pvbench.imulink loops LOGS LINK.npz
python -m pvbench.imulink run LIBRARY WORK --loops LINK.npz --replay vioReplay
python -m pvbench.imulink run LIBRARY WORK --loops LINK.npz --replay vioReplay --tags
python -m pvbench.imulink score LIBRARY WORK --csv benchmarks/imulink.csv
python -m pvbench.imulink links LIBRARY WORK --loops LINK.npz
```

`LOGS` is the collection of match logs ([datasets](../datasets/README.md)), and `VIO_PRESETS` must point at
`vio-core/imu-presets.json`. The replays take about 20 minutes with 9 at a time, and `WORK` 24 GB.
