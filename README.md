# battery-monitor

A small electric-vehicle style battery monitoring stack in C++20, with a pack simulator and a
browser page that replays its logs.

**[Try the live replay](https://nothing17777.github.io/battery-monitor/)**

![Replay of an internal short circuit](docs/img/replay.png)

**This is a simulation.** Every cell parameter is synthetic. It has never run on a vehicle, a
microcontroller or real cells, and it is not safety certified.

## Quick start

Needs a C++20 compiler and make. No other dependencies. Run from the repository root.

```sh
make test      # unit tests, then again with ASan/UBSan, ring buffer with TSan
make report    # the four result tables below (four processes at once)
make tune      # the filter tuning grid
make docs      # regenerate docs/data/*.json
python3 -m http.server -d docs     # then open http://localhost:8000
```

`docs/` is a static page (plain HTML, CSS and JavaScript, relative URLs), so it can be served
by GitHub Pages as it is.

## What it does

- **Simulator** (`src/sim`): 12 cells in series. Each has an open-circuit voltage curve, a series
  resistance, one RC pair and a one-node thermal model, with its own capacity and resistances.
  Adds sensor noise, a current-sensor bias, a random drive cycle and injected faults.
- **CAN layer** (`src/core/dbc.*`, `can.hpp`): 8-byte frames described by
  [`config/pack.dbc`](config/pack.dbc), read by a parser for a small DBC subset (documented at
  the top of `dbc.hpp`). Each frame carries a 4-bit rolling counter and a CRC-8 (SAE J1850).
- **Core** (`src/core`): written as firmware would be. Fixed-size storage, no allocation after
  start-up, built with `-fno-exceptions`, a 10 Hz step function, and a lock-free
  single-producer single-consumer queue between receive and control.
- **State of charge**: an extended Kalman filter per cell, compared with coulomb counting.
- **Safety**: init, standby, drive, charge and fault states. Faults are debounced and latched,
  and any fault requests that the contactors open.

## Architecture

```
simulator --CAN frames--> Bms::onFrame --> SPSC ring --> Bms::step (every 100 ms)
    ^                     (receive side)                   |-- check CRC and counter, decode
    |                                                      |-- SafetyMonitor::step
    |                                                      |-- Ekf predict/update per cell
    +--------------- contactors closed? -------------------+
```

The loop is closed: when the monitor opens the contactors, the simulated current stops.

| Fault | Condition | Held for |
|---|---|---|
| over voltage | a cell above 4.25 V | 0.5 s |
| under voltage | a cell below 2.80 V | 1 s |
| over temperature | a cell above 60 °C | 2 s |
| stuck sensor | the same voltage reading 30 samples running | about 3 s |
| low cell | a cell 40 mV under the median (20 s low-pass), checked only while the median is at least 3.50 V | 5 s |
| comm timeout | a message more than 0.5 s old, or one missing 2 s after start | - |

## How it is tested

- Byte-level vectors for both byte orders, signed and saturating values, the published CRC check
  value, every single-bit flip of a frame, parser errors with line numbers.
- Every injected fault scenario raises its expected fault; a lossy link alone raises nothing.
- A test replaces the global `operator new` and runs every scenario with a zero-allocation
  check. It would not see a direct call to `malloc`.
- The ring buffer and `Bms` run with real producer and consumer threads under ThreadSanitizer.
- The estimator tests include cells that disagree with the filter's model.
- CI (`.github/workflows/ci.yml`) runs `make test` on Ubuntu.

## Measured results

Measured on an Apple M5 Pro (18 cores, 48 GB), macOS 26.6, Apple clang 21. The runs are seeded
and deterministic on one platform; another compiler or maths library may differ slightly.

Filter settings and thresholds were chosen using **seeds 1-50**. The tables use **seeds 1000
and up**, which played no part in those choices.

### State of charge: `./build/bms_tool soc`

RMSE in percentage points of charge, 200 seeds, 30-minute drives. "Wrong" means both estimators
start 20 points off. "EKF worse" counts runs where the filter had the larger error.

| Cells vs filter model | Initial guess | EKF | Coulomb | EKF after 300 s | Coulomb after 300 s | EKF worse |
|---|---|---|---|---|---|---|
| matched | wrong | 0.49 | 20.02 | 0.50 | 20.02 | 0/200 |
| matched | exact | 0.49 | 0.74 | 0.50 | 0.77 | 13/200 |
| mismatched | wrong | 5.27 | 20.11 | 5.23 | 20.13 | 0/200 |
| mismatched | exact | 5.27 | 2.29 | 5.23 | 2.49 | **199/200** |

**The matched rows flatter the filter**: the simulator and the filter use the same model family,
and the same voltage curve. The mismatched rows are closer to the point: capacity down 10%,
resistances up 40-50%, RC capacitance down 40%, plus voltage hysteresis the filter knows nothing
about. The filter's error grows about tenfold, and if the starting value is already right,
plain coulomb counting is clearly better. The filter's advantage here is only that it recovers
from a bad start.

Tuning (`make tune`) was done on the matched model only. Several grid points tie at 0.49; the
one that relies least on the voltage model (`qSoc` 1e-10, `r` 1e-2) was taken.

### Detection latency: `./build/bms_tool latency`

200 seeds, 15-minute runs. For voltage and temperature faults the clock starts when the *true*
value crosses the limit; for sensor, short and link faults it starts at injection.

| Scenario | Detected | Median s | Min s | Max s |
|---|---|---|---|---|
| over voltage | 200/200 | 3.0 | 0.0 | 9.9 |
| under voltage | 121/200 | 1.1 | 0.7 | 195.3 |
| over temperature | 200/200 | 7.6 | 4.7 | 11.0 |
| stuck sensor | 200/200 | 2.9 | 2.8 | 2.9 |
| internal short, 0.2 ohm | 200/200 | 50.3 | 22.0 | 221.7 |
| lost message | 200/200 | 0.5 | 0.5 | 0.5 |
| corrupted message | 200/200 | 0.5 | 0.5 | 0.5 |

- **Under voltage**: in 79 runs the weak cell was caught first as a *low cell*, which opened the
  contactors. In 78 of those it then never reached 2.80 V; in 1, under voltage was not raised
  although the true value had crossed the limit.
- **Over voltage**: in 64 runs sensor noise tripped the limit just before the true voltage
  reached it. Those runs count as detected but have no latency.
- **Over temperature** is slow because noisy, 0.5 °C-step readings dither around the limit while
  the true temperature creeps up, and each dip restarts the debounce.

### Internal short resistance: `./build/bms_tool short`

| Short | Detected within the run | Median s |
|---|---|---|
| 0.1 ohm | 200/200 | 21.5 |
| 0.2 ohm | 200/200 | 50.3 |
| 0.5 ohm | 111/200 | 485.6 |
| 1.0 ohm | 4/200 | 553.2 |
| 2.0 ohm | 0/200 | - |

Only hard shorts are found. Leaks of 1 ohm and above (under about 4 A) mostly or entirely go
unnoticed in the 12 to 13 minutes after they start.

### False alarms: `./build/bms_tool false`

100 fault-free runs per case. A fault is counted as justified only if a true cell value had
already broken a voltage or temperature limit (for example, running the pack flat).

| Case | Simulated hours | Justified | False alarms |
|---|---|---|---|
| clean link | 100 | 2 | 1 (low cell) |
| 1% loss + 1% corruption | 100 | 0 | 0 |
| mismatched cells | 100 | 6 | 9 (low cell) |
| discharged until low | 67 | 50 | 2 (low cell) |

On the lossy link, all 250,184 damaged frames were rejected by the CRC. That is expected: the
simulator damages a single bit, which a CRC-8 always catches. Several flipped bits can slip
through (roughly 1 in 256 for random damage), and that was not measured. The rolling counters
reported 502,786 missing frames against 502,812 dropped or rejected; a loss at the very end of
a run has no later frame to reveal it.

## Limitations

- Simulation only. No hardware, no timing or worst-case execution time measurement, no
  watchdog, no redundancy, no contactor feedback or pre-charge.
- No over-current or short-circuit protection, no cell balancing, no power limits.
- Cell parameters do not change with temperature or age in the filter.
- A current-sensor fault or a stuck temperature sensor is not detected.
- Stuck-voltage detection relies on noise making healthy readings change; a very quiet sensor
  at rest could raise a false alarm.
- The low-cell check is off when the pack is nearly empty, and mismatched cells can trip it.
- The simulator does not allow regeneration above 85% charge, standing in for a power limit a
  real system would have to send to the motor controller.
- The CAN layer handles 11-bit IDs, 8-byte frames and no multiplexing.

## License

MIT
