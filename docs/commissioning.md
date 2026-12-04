# Configuration and hardware commissioning

## Configuration reference

All values are in `include/config.hpp`.

| Group | Parameters | Purpose |
|---|---|---|
| Safety gates | `COMMISSIONING_COMPLETE`, `*_VERIFIED` | Compile-time evidence gates. Only motor direction is verified in the offline build. |
| Automatic startup | `AUTO_HOME_ON_STARTUP`, `AUTO_TRACK_ON_STARTUP` | Both false by default; this release requires an explicit tracking start |
| Direction | `HOME_SEEK_ENCODER_DIRECTION`, `DISTANCE_CHANGE_PER_POSITIVE_MOTION` | Must be measured, never assumed |
| Limits | `TRAVEL_MIN_COUNTS`, `TRAVEL_MAX_COUNTS` | Normal-motion envelope after home |
| Commissioning jog | `COMMISSIONING_JOG_ENABLED`, `COMMISSIONING_MAX_JOG_COUNTS` | Temporary supervised short relative jog; default disabled |
| Travel survey | `TRAVEL_SURVEY_ENABLED`, provisional min/max, maximum step, stall/timeout | One-way, post-home range survey; default disabled |
| PWM | `MOTOR_START_PWM`, `MOTOR_RUN_PWM`, `MOTOR_HOMING_PWM`, `MOTOR_APPROACH_PWM`, `MOTOR_MIN_PWM` | Boost, cruise, homing and approach duty |
| Motion safety | boost/ramp, command/move timeout, tolerance, progress and decel window | Start behaviour, Timer 2 control lease and communication lease |
| Homing | seek/backoff counts, reverse limits, progress windows and phase timeouts | Bounded seek/backoff and independently verified reference candidate |
| Sensor | I2C address, sample/I/O/validity timeout and median sample count | VL6180X acquisition and validation |
| Tracking | target, deadband, counts/mm, correction bounds, settle and convergence limits | Step controller |
| Telemetry | `TELEMETRY_INTERVAL_MS` | 100 ms compatibility cadence |

## Next supervised physical session

Start with the checked-in configuration. Explicit HOME is available because motor direction was verified in December. Survey, jog, normal moves and tracking are gated. Keep both startup flags false throughout the session. Assign one operator to the console and a second to the motor power disconnect during powered checks. Support the moving assembly, clear the travel path, and arrange a fixed measurement datum and a PWM/enable probe. Inspect the L298N enable jumper and wiring before powering. Use the disconnect if STOP fails to drop motor drive, movement takes the wrong direction, the carriage approaches an unexpected obstruction, or the motor sounds or heats abnormally.

1. Record the git revision, configuration, load, orientation and supply conditions. Identify the Nano USB port before the session. At the bench, with motor power disconnected, build and upload. Replace `PORT` with the actual device path.

   ```bash
   pio run -e nanoatmega328
   pio run -e nanoatmega328 -t upload --upload-port PORT
   python3 val/lifter_diagnostics.py PORT --console --events bench.events --csv bench.csv
   ```

2. Type `status`, `diagnostics` and `monitor`. Expect firmware 2.1.1, Idle, PWM 0 and complete CSV triplets near 10 Hz. Check startup, reset and reconnect with a clear mechanism before allowing motion. Check bridge enable during Nano reset and bootloader startup as well as during Idle. With the motor still isolated, measure the optical face and probe datum and compare ToF at 5, 10, 15, 20, 30 and 50 mm on representative surfaces and angles. Remove the target and record validity, range status and recovery. Abort powered tracking plans if missing targets can masquerade as plausible measurements.
3. Start a short distance below the upper stop with enough room for at least 20 counts of seek progress. Restore motor power and type `home`. Observe the upward seek, stop, downward backoff and stationary candidate. Verify upper-stop contact independently and measure the retreat. If correct, type `confirm SEQUENCE` using the sequence printed by that HOME. Verify encoder zero, homed flag and PWM 0. If contact or backoff cannot be verified, type `stop` and investigate. A start right against the stop can fault for insufficient initial movement. Reposition with the drive isolated using the approved fixture procedure.
4. Repeat short HOME cycles over the expected load range with the same physical datum. Record several independent reference and backoff measurements, including variation and settling. The commanded retreat is 320 counts and the software permits up to 40 additional backoff counts. Establish the allowable variation from the probe clearance and measurement uncertainty before signing off. Progress to mid-stroke, then a known near-lower position with measured clearance. Record seek duration and displacement for each start. Confirm only after observation. Abort on timeout, encoder sign disagreement, loss of progress, loss of communication or any obstructed seek. Keep the lower mechanical stop clear.
5. With physical homing evidence recorded, use the dedicated survey profile below. Start with the narrow envelope and short moves. For each `relative -100` or smaller admitted step, record starting position, `Move completed` count, page 22 cutoff count from `diagnostics`, independent displacement and encoder position after a further dwell. Assess repeatable minimum movement before selecting a tracking correction size. Confirm that final error and observed residual motion fit the provisional 30- and 40-count limits, and stop if the encoder continues moving after completion or any observed clearance is consumed. Perform repeated longer displacement measurements with a common datum in both directions when safe directional motion is available. Calculate counts/mm from settled encoder deltas and use reversals to estimate lost motion. Use mechanical clearance and worst observed coast to define conservative software travel limits.
6. From a clear position test `stop` during seek and during supervised moves. Measure enable drop and actual stopping distance separately. Test cable loss, reset and power interruption under controlled conditions, and verify that faults or recovery never initiate motion. Check actual I²C lockup recovery with drive isolation or an independent disconnect and suitable test equipment. Record the worst observed stopping distance and abort if the planned travel margins cannot contain it.
7. Verify distance changes with a measured encoder move and known target geometry. Once the homing, travel, direction and sensor evidence supports it, prepare a reviewed tracking build with `TRAVEL_SURVEY_ENABLED=false`, verified travel limits and feedback sign, and the corresponding gates. Keep startup flags false. With the target and mechanism safely in the operating range, use `standoff 10` if 10 mm was accepted by the bench measurements, then `track`. Observe the first correction and settled probe displacement. Use `hold` or `stop` before changing the fixture. Abort if the first movement increases error, feedback is lost, corrections oscillate, clearance is consumed or the mechanism fails to settle.
8. After a converging supervised run, test disturbances, target loss, sensor faults during motion, link loss and fault recovery. Verify the bridge actually disables and measure stopping distance. Extend to representative loads, orientations and endurance duration only after checking temperatures, clearances and repeatability.

Use a separate terminal for read-only observation.

```bash
python3 val/lifter_diagnostics.py --follow bench.events
```

All physical checks PHY-01 through PHY-19 from the handover remain open at their recorded baseline status. Store the evidence with the tested revision and measured acceptance criteria.

## Dedicated travel-survey build

Travel survey reuses `MOVE_RELATIVE (0x03)` but is isolated from both unhomed commissioning jogs and normal verified-limit motion. It is disabled by default.

Enable it only after direction and manual homing have passed:

```cpp
COMMISSIONING_COMPLETE = false;
MOTOR_DIRECTION_VERIFIED = true;
HOMING_VERIFIED = true;
TRAVEL_LIMITS_VERIFIED = false;
AUTO_HOME_ON_STARTUP = false;
AUTO_TRACK_ON_STARTUP = false;
COMMISSIONING_JOG_ENABLED = false;
TRAVEL_SURVEY_ENABLED = true;
```

Initial provisional controls are:

```text
TRAVEL_SURVEY_MIN_COUNTS = -500
TRAVEL_SURVEY_MAX_COUNTS = 0
TRAVEL_SURVEY_MAX_STEP_COUNTS = 100
TRAVEL_SURVEY_STALL_TIME_MS = 500
TRAVEL_SURVEY_TIMEOUT_MS = 3000
```

Compile-time checks reject a survey build with automatic homing/tracking, completed commissioning, a reversed envelope, or an envelope above backed-off home zero.

Procedure:

1. Manually HOME. Require HOME_CANDIDATE, independently verify the physical reference and clearance, confirm the matching sequence, then require HOME_COMPLETE with encoder zero.
2. Send `relative -25` first. Require ACK followed by MOVE_COMPLETE between `-20` and `-30` counts, no physical approach toward the upper stop, and no abnormal current/noise.
3. Continue with negative steps no larger than 100 counts. Every target and every measured position must remain inside the provisional envelope.
4. Confirm `relative 1` is rejected with NACK `0x05`; positive survey movement is never allowed, even when below zero. To return upward, issue a new supervised HOME rather than a positive survey move.
5. Confirm `relative -101` is rejected with NACK `0x05`.
6. At `-500`, confirm another negative request is rejected with NACK `0x05`.
7. Test STOP during a survey move. Require motor disable, STOP ACK, IDLE status, no automatic continuation and no later MOVE_COMPLETE for the cancelled move.
8. Test an encoder-disconnect or safely simulated no-progress condition. Require FAULT `0x20` within 500 ms and immediate motor disable.
9. With PING active and encoder progress continuing, confirm a survey cannot drive beyond 3000 ms. Timeout produces FAULT `0x21`. Confirm a second survey command cannot replace the first.
10. If more range is known to be physically safe, power down, review the log, extend only `TRAVEL_SURVEY_MIN_COUNTS` by a conservative increment, rebuild, re-home and repeat. Do not increase the 100-count step limit to accelerate the survey.
11. Record the last safe count before the required physical clearance. Configure the final `TRAVEL_MIN_COUNTS` and `TRAVEL_MAX_COUNTS`, disable survey mode, and only then set `TRAVEL_LIMITS_VERIFIED=true`.

When `TRAVEL_LIMITS_VERIFIED=true`, the survey path is not used. Normal and tracking motion remain governed solely by the final software limits.
