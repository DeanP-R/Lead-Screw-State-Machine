# Nano controller architecture

The motor driver owns bridge pins and the Timer 2 control lease. Homing owns its seek/backoff phases. The state machine admits operations, enforces travel and feedback conditions, and owns fault recovery. The command handler adds sequence admission within the serial session. Encoder counts are saturated signed 32-bit values on AVR. The sensor pipeline starts and polls single-shot reads cooperatively.

## State transitions

| State | Entry and actions | Motor and sensor conditions | Exit |
|---|---|---|---|
| Idle `0` | Successful setup, STOP, completed move, confirmed home, or successful clear. Disable output. Home validity depends on the preceding transition. | Off. Sensor may report invalid. | Eligible HOME → Homing. Eligible move → Moving. Eligible START_TRACKING → Tracking. Initialisation or runtime safety error → Fault. |
| Homing `1` | Idle and motor direction verified. Invalidate home; start seek. Optional startup HOME additionally requires commissioning and homing verification. | Seek or backoff PWM only during driven phases. Motor off during settling. Sensor range is independent. Seek/backoff progress, direction, displacement and time checks apply along with communication and control leases. | Completed seek/backoff → Home candidate. STOP → Idle without home. Failure → Fault. |
| Home candidate `6` | Backoff and settling complete. Snapshot position and emit candidate frame. Home stays invalid. | Off. Encoder position must stay stable. Sensor range is independent. Communication lease stays active. | Matching CONFIRM_HOME after independent inspection → Idle with new zero. STOP → Idle without home. Position change, timeout or compare-and-zero failure → Fault. |
| Moving `2` | Idle with accepted absolute, referenced relative, commissioning jog, or survey command. Freeze target, sequence and start time. | Target direction only. Apply mode envelope and progress and time checks. Sensor range is independent. | Target met or crossed → drive off, then stationary confirmation → Idle. STOP → Idle. Reverse travel, encoder errors, limit, stall, timeout or settling failure → Fault. |
| Tracking `3` | Idle, commissioning gates open, confirmed home and fresh valid sensor streak. Start holding. | Off during hold, settling, and invalid data. While driving, each correction has its own encoder target and move checks. Require a fresh sample and three consecutive valid samples. | STOP or STOP_TRACKING → Idle. Prolonged invalid/stale measurement, travel limit, divergence, motion failure or communication timeout → Fault. |
| Fault `5` | Capture diagnostics, disable bridge, discard active operation and invalidate home. | Off. Sensor continues sampling if initialised. | CLEAR_FAULT → Idle after applicable recovery check. STOP remains in Fault. |
| Reserved `4` | No normal entry. | No permitted output. | Unexpected state → Fault. |

The optional automatic HOME entry is dormant in the checked-in build. Automatic tracking is rejected at compile time. Tracking always requires a new explicit start after the reference is confirmed.

## Command acceptance

| Command | Idle | Homing | Candidate | Moving | Tracking | Fault |
|---|---|---|---|---|---|---|
| HOME | Direction gate | Busy | Busy | Busy | Busy | Invalid state |
| MOVE_ABSOLUTE | Confirmed home and verified target/envelope | Busy | Busy | Busy | Busy | Invalid state |
| MOVE_RELATIVE | Verified ordinary move, bounded unhomed jog, or isolated survey as configured | Busy | Busy | Busy | Busy | Invalid state |
| START_TRACKING | Confirmed home, all gates, fresh sensor | Busy | Busy | Busy | Busy | Invalid state |
| CONFIRM_HOME | Invalid | Invalid | Matching HOME sequence; position unchanged | Invalid | Invalid | Invalid |
| STOP_TRACKING | Invalid | Invalid | Invalid | Invalid | Stop → Idle | Invalid |
| STOP | Disable | Cancel | Discard | Cancel | Cancel | Disable and hold fault |
| CLEAR_FAULT | Invalid | Invalid | Invalid | Invalid | Invalid | Applicable recovery check |
| SET_STANDOFF | Valid value | Valid value | Valid value | Valid value | Applies to subsequent corrections | Valid value |
| PING, GET_STATUS, GET_DIAGNOSTIC, telemetry enable/disable | Allowed | Allowed | Allowed | Allowed | Allowed | Allowed |

Valid movement commands additionally pass motion-sequence admission. Unknown commands and out-of-range parameters are rejected. A queued STOP wins over ordinary packets in the same drain. An ordinary request already waiting while an active operation finishes cannot start its replacement on that iteration.

## Control invariants and time bounds

- Startup drives D9 low before making it an output. Only admitted operation phases can command nonzero PWM. Fault, idle, and reference-candidate states require disabled output. An invalid internal state latches a fault.
- Routine commands cannot replace active motion. Move timeouts use subtraction in the AVR unsigned 32-bit clock domain. Timeout decisions win over late target/progress observations. Survey uses its own 500 ms progress and 3 s total bounds. Normal moves use 500 ms and 8 s, with a separate driver command expiry. Homing has independent seek/backoff limits.
- Only progress in the commanded direction refreshes motion progress. Sustained motion in reverse faults; excursions past an active envelope fault. Counts saturate on overflow and a discontinuity larger than the configured full homing seek faults. A physical maximum count rate, detection of smaller encoder noise, and freedom from missed edges require hardware evidence.
- Movement completion reports the settled position after 80 ms without a count change. The drive-disabled phase is bounded to 400 ms and checks the configured travel envelope, coast and final target error. STOP cancels the active operation immediately and residual mechanical movement can continue.
- Runtime Wire operations check address status, returned byte count, and a 3 ms per-transaction timeout. Single-shot polling returns to the control loop between polls. A 50 ms measurement deadline applies. Sensor loss stops an active tracking correction; a returning stream must rebuild its validity streak. About one second without usable measurements latches SENSOR_TIMEOUT. Startup uses Pololu's configuration routines and checks their final status, the Wire timeout latch and interrupt configuration. The library reports its last transaction status, so intermediate configuration NACKs that escape these checks remain possible.
- A valid PING renews the 1.5 s communication lease. An accepted motion starts its own lease. Missing keepalive cancels homing, a candidate, a move or tracking and latches Fault. An expired lease wins over a same-iteration PING.
- Ordinary output is best effort. A complete ten-byte frame is queued only when space is available. A saturated sender drops frames and increments a counter, allowing control and STOP handling to proceed. Diagnostic snapshots remain readable after the fault has been cleared, until another fault or reset.
- Clearing any fault leaves the motor off and home invalid. Sensor initialisation failure requires successful reinitialisation. SENSOR_TIMEOUT requires a fresh valid streak. Encoder and mechanism faults may require inspection and supervised re-homing because stationary firmware cannot prove a mechanical repair.

## Timer 2 and reset limits

Timer 2 is reserved for a 1 kHz AVR interrupt. If the foreground loop stops servicing the motor for 150 ticks while drive is armed, the interrupt disconnects OC1A PWM and drives the D9 port latch low. The cutoff remains latched until foreground code observes it and records a fault. This path uses the existing Nano hardware and does not share the main control deadline or Wire calls. It requires a running CPU clock and interrupt delivery. The timer pin mapping and interrupt vector were checked in the Nano build.

The ATmega328P watchdog reset is deliberately disabled by this application. The selected PlatformIO board definition specifies the legacy ATmegaBOOT image and 57,600-baud upload profile. The installed Arduino package also supports an Optiboot Nano profile. The legacy image has no `wdr` instruction or early watchdog-control register access identifiable in the installed disassembly. Compatibility must be established on the actual unit before relying on watchdog resets, including its response to watchdog reset and its handoff of MCUSR. The application reports only reset flags visible after bootloader entry and reports zero as unavailable.

During reset the MCU may release D9. Its firmware latch, Timer 2 and watchdog cannot guarantee how the bridge then behaves. Verify the installed enable circuit, bootloader, reset and brown-out waveform, STOP latency, and drive behavior if interrupts cease. Firmware also cannot distinguish a physical end stop from an intermediate obstruction based only on encoder stall.
