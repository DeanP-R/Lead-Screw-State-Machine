# Engineering audit and verification

This report records the reliability baseline through `11d02ea`. The subsequent functional suite, AVR review and new build results are in [functional-verification.md](functional-verification.md).

The Nano remains the production target. No device was connected or flashed. Checked-in commissioning gates remain off. Mechanical counts, direction placeholders, PWM settings and standoff settings retain their baseline values. Protocol 2 adds an explicit home-confirmation step, motion sequence ordering and a communication lease. Its diagnostic frames use the existing UART and CRC framing.

## Previous audit findings

All five baseline probes in commit `3143fa7` failed against the original implementation. The Wire probe tested that a timeout was configured. The final suite also injects runtime bus and ranging faults and separately ages out the timer control lease.

| Finding | Cause and correction | Before → after |
|---|---|---|
| Bus stall could leave output on | The Pololu timeout bounded its measurement loop while AVR Wire lacked a transaction timeout. Wire now resets its controller on transaction timeout. Runtime acquisition checks short reads/NACKs and polls measurement readiness cooperatively. The Timer 2 lease independently disconnects PWM if loop service stops while interrupts continue. | `wire` failed → passed. `sensor-io` and `cutoff` pass. |
| Incorrect home after obstruction or stationary seek | The seek stall path could back off and declare zero without prior progress or independent evidence. A stationary seek faults. Stall after progress can produce a candidate, which requires explicit externally verified confirmation. The encoder reference update compares and clears atomically. | `stationary-home` failed → passed. `obstruction` and `backoff` pass. |
| Active tracking ignored invalid distance | The active-correction branch returned before checking freshness. Sensor checks now precede correction updates. Invalid data stops that correction, clears the filter window and requires a new validity streak. | `tracking` failed → passed. `sensor-io`, `stale` and `tracking-invalid-start` pass. |
| Survey could replace active motion | The survey path bypassed the shared idle admission check. All relative commands now use that check before their mode gates, including survey and commissioning jog. | `survey` failed → passed. `lost-survey` passes. |
| Encoder reversal refreshed the stall timer | The drive progress detector measured absolute displacement. It now uses signed displacement from the last accepted progress position, faults on sustained reverse movement, and checks expiry before recording late progress. Homing also checks backward travel relative to the progress high-water mark. | `reverse` failed → passed. Original Unity stall/timeout cases and the rollover case pass. |

The adjacent review also addressed parser resynchronisation and partial expiry, motion replacement and duplicate handling, transport backpressure, unexpected states, signed overflow in travel arithmetic, encoder saturation, interrupt state restoration, and the use of elapsed time throughout the control logic. The firmware uses no microsecond deadlines of its own. AVR Wire owns its transaction timer and uses unsigned elapsed-time comparisons. Firmware configuration is compiled and there is no persisted motion or calibration state to restore.

## Verification matrix

**N** native host test, **S** deterministic production-code simulation with hardware doubles, **A** Arduino Nano compilation or AVR binary inspection, **I** source inspection, **H** physical test outstanding. All cited automated checks passed.

| ID | Required behaviour | Implementation and automated evidence | Remaining physical verification or limit |
|---|---|---|---|
| BOOT-01 | Startup and reset inhibit motion and discard home | `main.cpp`, `motor_driver.cpp`, `initialiseStateMachine`. N startup/recovery, S `stop-reset-*`, A timer and interrupt linkage. | H EN pin voltage and carriage behavior during reset, bootloader, power loss and USB open. |
| OUT-01 | Fault, idle and candidate hold output off; no restart after clear | State transitions, `latchFault`, `clearFault`, timer lease. N startup/recovery, S fault cases and randomized invariants. | H actual bridge disable and coast/holding. |
| OUT-02 | Blocked foreground and blocked UART TX do not sustain PWM indefinitely | Timer 2 compare ISR, bounded frame TX. S `cutoff` and `serial`, A `TIMER2_COMPA` vector and OC1A pin mapping. | H stuck SDA/SCL and ISR latency. Cutoff depends on running clock and interrupts. |
| OUT-03 | STOP wins and cancels every motion class | `main.cpp` RX drain and `requestStop`. N all motion-state STOP, S `survey`, `serial`, `jog`, `stop-reset-*`. | H STOP latency, USB and real serial buffering. STOP can be lost before decode if RX overflows. |
| REF-01 | Failed or unverified homing cannot establish zero | `homing.cpp`, atomic compare-and-zero, candidate admission. S `stationary-home`, `obstruction`, `backoff`, `stop-reset-*`, A/I encoder atomic block. | H physically identify the end-stop reference, repeatability and safe backoff. |
| MOV-01 | Motion requests are gated, isolated, bounded and non-replaceable | `requestMoveAbsolute`, `requestMoveRelative`, `updateMove`. N survey isolation, limits, timeouts, S `survey`, `jog`, `bounds`, `serial`. | H actual direction, envelope clearance, overshoot and legitimate count rate. |
| MOV-02 | Stall, reverse, discontinuity and overflow fail closed | Signed progress, encoder overflow signal, progress/absolute deadlines. N stall and total timeout, S `reverse`, `encoder`, `rollover`, `bounds`, A/I ISR path. | H disconnect, wiring reversals, noise and thermal behavior. Stationary movement and disconnected encoder are indistinguishable without further hardware evidence. |
| SEN-01 | Sensor transactions are bounded and failures are reported | `distance_sensor.cpp`, Wire timeout and sampling state. S `wire`, `sensor-startup`, `sensor-io`, A/I AVR Wire linkage. | H actual bus recovery, ranging timing and full initialization behavior. Pololu initialization does not expose intermediate transaction outcomes. |
| SEN-02 | Tracking requires valid, usable, fresh sensor and cannot sustain drive after loss | `updateTracking`, freshness/filter logic. N sign and limits, S `tracking`, `sensor-io`, `stale`, `tracking-invalid-start`. | H first correction direction, surface/optical behavior, invalid-data stop latency, convergence. |
| COM-01 | Corrupt, invalid, partial, duplicate and old requests cannot enable inappropriate motion | `protocol.cpp`, `comms.cpp`, `command_handler.cpp`. N frame/CRC, S `serial`, `jog` sequence wrap, 80,000 reproducible randomized events, Python framing. | H UART RX overflow and actual client scheduling. Eight-bit sequence ordering is session-local, with finite replay horizon. |
| COM-02 | Link loss cancels each active mode; same-iteration PING cannot extend expired lease | `checkCommunication`, `main.cpp`. S `communication`, `lost-home`, `lost-survey`, `lost-tracking`, `jog`. | H unplug/reconnect, scheduling margin and USB reset. |
| TIM-01 | Deadlines survive rollover and delayed service | Elapsed arithmetic in control, sensor, parser and driver; S `rollover`, `stale`, `cutoff`, `communication`, randomized clock events; I. | H AVR timing under actual interrupt load. |
| CFG-01 | No unreviewed commissioning values or runtime bypass | `config.hpp` static checks, actual production admission and distinct temporary profiles. N configuration gates, S and A default/survey/tracking/jog. | H commissioning sign-off for physical parameters. |
| DIA-01 | Faults and rejections are diagnosable without plain text on UART | Protocol pages, latest snapshot, counters and host decoder. S `serial` and `cutoff` snapshot, Python diagnostic tests. | H real UART/USB integration. Reports requested PWM and reason, not measured bridge output. |
| DIA-02 | Reset cause and safety scope remain explicit | MCUSR captured after bootloader, legacy bootloader evaluation, no firmware watchdog reset enabled. A/I. | H installed bootloader, fuses and reset-cause preservation. Host test resets simulate setup, not AVR watchdog or bootloader execution. |

## Resource utilisation and verification results

| Arduino Nano build | Flash / 30,720 B | Static RAM / 2,048 B |
|---|---:|---:|
| Baseline `4621f8c` | 9,718 B (31.6%) | 542 B (26.5%) |
| Release defaults | 14,472 B (47.1%) | 615 B (30.0%) |
| Temporary survey compile | 15,092 B (49.1%) | 616 B (30.1%) |
| Temporary tracking compile | 16,994 B (55.3%) | 636 B (31.1%) |
| Temporary jog compile | 14,932 B (48.6%) | 616 B (30.1%) |

The default changes add 4,754 flash bytes and 73 static RAM bytes. In-progress target builds measured 12,732/579, 13,046/584, 14,164/615 and 14,394/615 flash/static bytes. The most demanding alternate build leaves 1,412 bytes after static allocation. The snapshot is 27 AVR bytes. Diagnostic queries use a single existing-size packet and avoid a page or text buffer. Existing Arduino UART/Wire queues remain. No application heap allocations were introduced.

An AVR `-Os -fstack-usage` build without LTO measured individual application frames of 45 bytes for the state update, 43 bytes for survey calculation, 40 bytes for homing update, 28 bytes for frame transmission, 24 bytes for sensor update and 23 bytes for the control loop before the final split of sensor polling and control. The Timer 2 frame was 6 bytes and PCINT encoder ISR 17 bytes in that inspection. Those numbers are per-function estimates; the deepest call chain, core and library routines, and overlapping interrupt stack still require a hardware high-water check. The clean production build emitted four existing Arduino-core unused-parameter warnings in `new.cpp`; application and host sources were warning-free under their respective flags.

Verification passed with PlatformIO 6.2.0, Atmel AVR 5.3.0, Arduino AVR 5.4.0 and VL6180X 1.4.0. Nine Unity tests ran directly against installed Unity sources. Six Python protocol/decoder tests passed. Twenty-four named simulation scenarios passed, plus 20 seeds × 2,000 events for each of the survey and tracking profiles. The same simulation set passed with AddressSanitizer and UndefinedBehaviorSanitizer. LeakSanitizer was disabled because the workspace runner is traced. The production Arduino build and the three temporary motion-enabled profiles all compiled. Those variants were built in temporary directories and were never uploaded.

```bash
bash test/verify.sh
# Direct Unity fallback when the Native PlatformIO registry package is unavailable:
UNITY_SRC=.pio/libdeps/native/Unity/src SANITIZERS=1 bash test/verify.sh
# Reproduce a particular fuzz seed:
SIM_SEED=7 bash test/run-simulation.sh
```

Simulation compiles the production loop, codec, transport, command handler, sensor state machine, motion driver, control logic and homing. It substitutes clock, Serial, Wire/VL6180X and encoder signals, and calls the same timer expiry core from a fake tick. Fault-injection cases check output, home validity and recovery conditions relevant to the failure. A random invariant failure prints its seed and event history. Real I²C electrical timing, Nano interrupt register behaviour and bridge inertia remain outside the simulator.

## Outstanding hardware checklist

- [ ] Identify the installed Nano bootloader and fuses. Capture bridge enable, D9 and motor behaviour through reset, power loss, brown-out, USB open, and bootloader entry. Establish reset-reason visibility before considering an AVR watchdog reset policy.
- [ ] Measure EN disable latency and motion coast with SDA/SCL stuck, UART RX/TX contention, serial disconnect, STOP, and Timer 2 cutoff. Verify that the installed enable circuit handles reset safely and assess interrupt starvation.
- [ ] Establish encoder and drive polarity, encoder count rate, noise margin and worst legitimate displacement per loop. Inject encoder disconnect safely. Measure thermal, torque and load behavior.
- [ ] Independently identify the intended reference. Exercise obstruction and stationary-start handling, seek/backoff polarity and timeouts, repeated references, clearance and physical candidate verification.
- [ ] Establish final travel limits with clearance, including approach overshoot. Verify survey arbitration, timeout and STOP while holding the real carriage.
- [ ] Check VL6180X identity, native range/status values, startup/recovery transactions, standoff and intended surface behaviour. Measure actual response to invalid range and loss of samples during active tracking.
- [ ] Exercise the protocol 2 client against the actual UART, including version/reset diagnostics, keepalive, sequence wrap/reconnect, the snapshot, and legacy telemetry logger parsing.
- [ ] Verify worst-case SRAM stack by watermark under real ISR and UART/I²C load. Record the physical test build, observed values and remaining electrical limits before changing commissioning gates.
