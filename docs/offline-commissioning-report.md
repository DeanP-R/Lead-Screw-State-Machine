# Lead screw lifter offline development report

The Arduino Nano build is ready for staged, supervised bench testing beginning with stationary checks and short observed homing. Physical commissioning remains open. Automatic startup motion, travel survey, commissioning jog and normal tracking are gated in the checked-in configuration. The operator can request supervised HOME because the physical motor direction was established on 3 December. This build was developed from `8221004` on `development/offline-commissioning`. See the [baseline record](offline-baseline.md) and [bench procedure](commissioning.md).

## Firmware changes

| Area | Commissioning baseline | Revised candidate |
|---|---|---|
| Seek travel and time | 6,000 counts, 5 s; general driver deadline 8 s | 9,000 counts and 12 s in the seek phase, with a separate 12.25 s driver deadline. Ordinary driver limit stays 8 s. |
| Home reference | Fixed delays after seek and backoff | Require 100 ms of encoder quiet before backoff and candidate, with a 500 ms bound for each phase. Check the seek envelope and bounded final backoff. Continue to require independent observation and the matching HOME sequence. |
| Motion completion | Reports first arrival within 5 counts or a crossing | Disable bridge drive at approach cutoff. Require 80 ms encoder quiet within 400 ms, at most 40 counts of coast and at most 30 counts of final target error. Exceeding those bounds faults. The Move Complete event records settled encoder position. Page 22 reports cutoff position. |
| Tracking | Committed conversion 356 counts/mm, 5–40-count corrections, comparison with the previous error | Provisional 100 counts/mm, configured 80–150-count correction window and a capped step outside the 2 mm acquisition band. Hold extends to 3 mm after acquisition. Require quiet, a 150 ms post-motion delay and five subsequent eligible distance samples before re-evaluation. Eight successive failed improvements against a reference error with a 2 mm threshold cause divergence fault. Accumulated improvement can reset this budget. |
| Sensor loss | Stops the current correction | Stops drive on loss of usable range and observes the resulting coast. A resumed correction requires fresh post-settling samples. Persistent loss faults. |
| Telemetry | Protocol 2 triplets and throttled live monitor | Protocol 2.1.1 firmware keeps the frame IDs, adds explicit homed and usable-distance bits, and records complete triplets, loss markers and events through the single UART owner. |

The 75 mm mechanical estimate at 100 counts/mm implies about 7,500 counts. At 925 counts/s the stroke takes about 8.1 seconds before acceleration and stall detection. The proposed 12-second seek leaves time for those effects and modeled speed variation. At 75% nominal speed the simulated near-lower seek produced a candidate at 12.031 seconds including backoff and settling. At 60% the seek timed out. Initial movement still requires 20 counts and wrong-direction/stall protections remain. A start adjacent to the stop can fault safely. An obstruction after enough signed movement may still produce a candidate and must be rejected by the operator.

A provisional 100 counts/mm comes from the extended survey estimate of 102.8 counts/mm. Electrical quadrature decoding and signed 32-bit encoder representation are unchanged. The smallest reported powered physical jog was about 100 counts and the observed coast was several to tens of counts. The correction and settling bounds use that order of magnitude for offline trials. At current deadband and scaling the regular correction reaches the 150-count cap. Smaller terminal steps are possible near the admitted limit down to 80 counts, below which tracking faults. The 150-count cap corresponds to roughly 1.5 mm before coast. A full median window after the extra delay helps avoid acting on samples taken while the carriage was moving. A 1 mm hold hysteresis limits repeat corrections at the quantisation boundary. The initial 10 mm setpoint and the threshold values need physical evidence at the actual inspection surface. No fixed ToF offset was added.

The bridge is disabled by setting enable low and putting both direction inputs low. The implementation uses the existing coast behaviour and does not add active braking. The requested-target envelope is checked at admission, and the active encoder envelope is checked during motion and settling. Passing the active envelope or faulting cannot contain physical coast. Position-limit placeholders were left gated until a physical clearance and margin are established. No closed-loop position trim is attempted after crossing. Referenced relative moves use the current encoder position. An unhomed supervised jog keeps its per-jog encoder origin reset.

## Reproduction and results

```bash
pio run -e nanoatmega328
SANITIZERS=1 bash test/verify.sh
```

The run used the installed PlatformIO AVR 5.3.0 platform, Arduino AVR core 5.4.0, avr-gcc 7.3.0, the cached Unity source, Python with pyserial and Linux PTYs. PlatformIO's cache was copied to a writable `PLATFORMIO_CORE_DIR` in this workspace environment. There were no compiler warnings. Final production build usage was 16,496 / 30,720 bytes of flash (53.7%) and 639 / 2,048 bytes of static SRAM (31.2%). The commissioning build used 15,344 and 625 bytes respectively. The changes added 1,152 bytes of flash and 14 bytes of static SRAM. Static SRAM excludes runtime stack use.

| Check | Result |
|---|---|
| Native Unity and Python | 9/9 and 7/7 |
| Scripted scenarios | 36 profile-scenario executions passed, including 2 fuzzer profiles with 40,000 events each. All 36 passed again with ASan/UBSan. |
| Full-stroke model | Eight homing cases passed their outcome checks. Candidate in 1.167 s from −40, 1.880 s from −700, 5.123 s from −3,700 and 9.220 s from −7,490 counts at nominal speed. Two adverse starts faulted as expected and an intermediate obstruction remained unconfirmed. |
| Randomized virtual plant | 3,000 complete cycles over 29,659,496 virtual ms (about 8.24 h), seed `0x4c494654`. 429 injected sensor faults recovered. Powered homing, movement and tracking exercised on each cycle. Aggregate powered ticks by state were 5,307,099 / 992,636 / 1,295,641. Controlled moves spent 887,329 ticks with PWM disabled before leaving Moving. CRC error counter saturated under injection. |
| Adverse range | A frozen but apparently valid range produced divergence fault after 1,482 powered ticks. The separately scripted stale timestamp and invalid range cases both stopped active correction. |
| PTY integration | Passed with the interactive diagnostics client, CSV capture, read-only events follower, standalone commands, reconnect, telemetry enable/disable and historic sender compatibility. |
| Mutations | Five isolated mutations detected, covering quiet time, invalid-sensor shutdown, seek deadline, CRC payload coverage and telemetry-off. Compiling a separate AVR mutant without PWM compare disconnect also caused the binary inspection to fail. |

The motor source in `motor_driver.cpp` and the AVR binary use Timer2 compare A in CTC mode at 1 kHz with 16 MHz clock, prescale 64 and compare 249. Inspection of vector 7 confirms that it clears the D9/PORTB1 latch and masks COM1A1/COM1A0 in TCCR1A. Timer1 remains available for D9 PWM and Timer0 for Arduino timekeeping. The encoder interrupt configuration stays on INT1 and PCINT2. The 150-tick cutoff depends on a running clock and interrupt service, and the watchdog reset remains disabled pending bootloader testing. Neither the native cutoff test nor the binary check measures electrical PWM, reset transients, physical emergency stopping or stopping distance.

## Remaining evidence

The simulator sweeps explicitly assumed mechanics and has no independently calibrated load/friction model. I²C fault injection simulates driver-level errors and omitted samples. It leaves bus-lock recovery and interrupt timing on the bench. Exact transfer-function, coast, backoff, travel margin, minimum effective move and achievable tracking accuracy are open. A long coast tail in development produced a correctly invalidated home candidate when a late count arrived. The nominal plant assumes a small static-friction floor, with zero-floor adverse cases accessible through plant controls. Sensor noise, range bias, and probe-to-optical datum around 10 mm require measurement. A stale value returned as a successful conversion is distinguishable only through lack of convergence during observable correction, so a plausible value while holding may mask this failure mode. CSV timestamps are host-receive times. The log leaves PWM, direction and command targets as asynchronous diagnostic pages, independent of the telemetry samples. None of PHY-01–PHY-19 was closed offline.

The firmware changes are in `config.hpp`, `motor_driver.hpp/.cpp`, `homing.cpp`, `state_machine.hpp/.cpp`, `tracking.cpp` and `command_handler.cpp`. The serial changes are in `val/lifter_diagnostics.py`. The plant, scenarios, tests and build checks are under `test/`. Supporting operation and protocol details are in the [commissioning guide](commissioning.md), [protocol](protocol.md) and [plant notes](virtual-lifter.md).
