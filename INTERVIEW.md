# Interview questions about this code

### 1. Walk me through your ring buffer. Why is it safe without a lock?
`SpscRing` in `src/core/ring.hpp`. Only the producer writes `head_` and only the consumer writes
`tail_`. `push` fills the slot and then stores `head_` with release; `pop` loads `head_` with
acquire, so it cannot see the new index without also seeing the data. The same pairing on
`tail_` stops the producer reusing a slot that is still being read. Each side reads its own
index relaxed. It is wrong with two producers or two consumers. `N` is a power of two so the
free-running indexes stay correct when they wrap.

### 2. What happens when the queue fills up?
`push` returns false and `Bms::onFrame` (`src/core/bms.cpp`) counts an overflow. The new frame is
dropped, the rolling counter later shows the gap, and a long gap becomes a comm timeout.
`Bms::step` pops at most 64 frames so a flood cannot stretch one control period.

### 3. How do you know nothing allocates after start-up?
`tests/test_noalloc.cpp` replaces the global `operator new` with a counting version and runs every
scenario, including overflow and reset, expecting no change in the count. All storage in `Bms`
is `std::array` or plain members. Gap: a direct `malloc` call would not be counted. The DBC
parser uses `sscanf`, which may allocate, but it only runs at start-up.

### 4. What is different about big-endian signals in a DBC file?
The start bit is the *most* significant bit, and the walk goes down within a byte then jumps to
bit 7 of the next byte: `nextBit` in `src/core/dbc.cpp` (`pos % 8 == 0 ? pos + 15 : pos - 1`).
`encode` and `decode` share it, and `fitsInFrame` uses it to reject signals that run off the
frame. `Current` in `config/pack.dbc` is big-endian and signed; `decode` sign-extends it.

### 5. What do the CRC and the rolling counter each catch? What gets past them?
The CRC (`crc8`, `frameCrc` in `src/core/can.hpp`) catches damaged contents and covers the ID.
The counter (`Bms::receive`) catches lost and repeated frames, which have perfectly good CRCs.
Past them: some multi-bit errors (about 1 in 256 random ones for 8 bits), exactly 16 lost
frames (the 4-bit counter wraps, so the timeout has to cover it), and a sender that computes a
valid CRC over wrong data.

### 6. Explain your Kalman filter.
`Ekf` in `src/core/ekf.hpp`. State is charge and RC voltage. `predict` integrates current and
decays the RC voltage; `P = F P F' + Q` with `F` diagonal. `update` predicts the terminal voltage
as `ocv(soc) - v1 - R0*I`, and it is "extended" because `ocv` is non-linear, so `H` uses the
local slope. The gain decides how much of the voltage error to apply. `Bms::step` predicts every
period but updates only when a new voltage sample arrived.

### 7. When is the filter worse than coulomb counting?
When the cells do not match its model and the starting value is right: 5.27 against 2.29 points
RMSE, worse in 199 of 200 runs (`reportSoc` in `src/tools/main.cpp`). Resistance it does not know
about looks like a change in charge. A flatter voltage curve would make it worse still, because
voltage then says little about charge. Options: estimate resistance online, use a temperature
and age dependent model, or trust voltage mainly after rest.

### 8. How did you choose the noise parameters? Did you overfit?
`tune` in `src/tools/main.cpp` grid-searches `qSoc` and `r` on seeds 1-20, on the matched model.
Results are reported on seeds 1000-1199. That avoids tuning on the test seeds, but not the larger
bias: both come from the same simulator. `r` is far above the simulated sensor noise variance
because it also has to absorb cell-to-cell model error.

### 9. Why debounce and latch faults?
`SafetyMonitor::Debounce` (`src/core/safety.hpp`) requires a condition on several steps in a row,
so one noisy sample does not open the contactors. Latching (`latched_` in `step`) stops the pack
reconnecting by itself when the symptom disappears because current stopped. `reset` refuses
while anything is still wrong and goes back to `Init`. The cost is latency; thresholds are in
`Limits`.

### 10. How do you detect an internal short, and why is it slow?
`SafetyMonitor::step` low-passes each cell's voltage minus the median and flags a sustained gap.
The median ignores one bad cell, unlike the mean. The low-pass (20 s) hides resistance spread
under load, at the price of delay: median 50 s for 0.2 ohm, and most 1 ohm shorts are missed.
Note that opening the contactors does not stop an internal short; in the replay the cell keeps
heating.

### 11. What false alarms did you find, and what did you change?
Low in the voltage curve the slope is steep, so small charge differences look like large voltage
gaps. On the tuning seeds this tripped the low-cell check, so it is now disabled when the median
is below 3.50 V (`Limits::lowCellMinMedian`), leaving under-voltage as the protection there.
Mismatched cells still trip it (9 of 100 runs). A better version would compare estimated charge
rather than raw voltage.

### 12. What would you change to put this on a microcontroller?
Call `onFrame` from the CAN receive interrupt and `step` from a timer task, and measure its
worst-case time. Use `float` if the FPU is single precision, precompute the `exp` in
`Ekf::predict`, replace the start-up `snprintf`/`sscanf` with a generated table, store the charge
estimate across power cycles, and add a watchdog, sensor plausibility checks and contactor
feedback. None of this has been done.
