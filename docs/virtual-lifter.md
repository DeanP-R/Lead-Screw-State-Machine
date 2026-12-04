# Virtual lifter

The Linux simulator links the production command dispatcher, CRC and serial transport, homing, move and tracking logic, motor driver, distance-sensor task and controller loop. Its UART is a Linux pseudo-terminal, while its stdin is a separate plant-control channel. It requires a C++11 compiler and Linux PTYs. The standalone Python clients use pyserial as before.

Build and run the virtual tracking profile in one terminal.

```bash
bash test/build-virtual-lifter.sh /tmp/virtual-lifter tracking
/tmp/virtual-lifter
```

The process prints a port such as `/dev/pts/7`. In a second terminal, connect using the actual diagnostic console.

```bash
python3 val/lifter_diagnostics.py /dev/pts/7 --console --events /tmp/lifter-events.log
```

An observer can read the decoded stream without opening the UART.

```bash
python3 val/lifter_diagnostics.py --follow /tmp/lifter-events.log
```

Use `home`, watch the motor stop and the candidate appear, then check the plant's position with `status` in the first terminal. Enter `confirm SEQUENCE` in the second terminal only after verifying the virtual reference. Try `absolute -150`, then `absolute -25`. To exercise tracking, set `surface 16` in the first terminal and issue `track` in the second. The virtual standoff should settle within the configured deadband. End with `stop` and `quit`. The owning client sends STOP on exit where the port remains available.

Available build profiles are `default`, `jog`, `survey`, `tracking`, `original-default` and `original-tracking`. Motion gates are enabled only in temporary headers for the indicated virtual or historical profile. The production configuration is unaffected. The real-time simulator accepts an optional speed multiplier from 0.5 to 3. Automated PTY tests use 2.5 and still send keepalives at an interval below the virtual motion lease.

| Plant stdin command | Effect |
|---|---|
| `status` | Print virtual time ms, axis position in encoder counts, velocity in counts/ms, encoder reading, PWM, ToF mm, controller state, and home validity |
| `surface 16` | Change the virtual surface position |
| `stall 1`, `encoder 1` | Freeze the motor or freeze the reported encoder respectively |
| `obstruction -500` | Block positive motion from below that coordinate. An obstruction above zero removes it. |
| `sensor 1`, `missing 1`, `bus 1` | Inject invalid range, absent device, or simulated Wire transaction timeout |
| `reverse 1`, `reverse-drive 1` | Invert the reported encoder sign or reverse the motor response |
| `pause 200` | Age Timer 2 and plant dynamics for 200 virtual milliseconds while skipping foreground service |
| `position -700`, `reset`, `quit` | Place the simulated axis, reinitialise firmware without moving the axis, or exit |

Set boolean controls back to zero to recover. Use the observer as a read-only client alongside either standalone command sender or console by passing the same event file to the UART owner.

## Plant assumptions

One virtual tick is 1 ms. The signed PWM request drives a first-order velocity model, with a simulated PWM dead zone of 110, a gain of 0.004 counts/ms per PWM unit, a 12 ms driven response and faster coast decay. Mechanical stops are placed at coordinates 0 and −5,400 counts. The encoder quantises continuous position; mechanical position survives firmware reset and encoder re-zeroing. Homing uses the firmware's existing seek envelope and 320-count backoff. The virtual screw uses 10 counts/mm as a position-scale proxy derived from the existing tracking gain. That gain does not establish actual screw pitch or encoder resolution. The scene measures distance against an independent surface with positive sign, an 18 ms sample conversion, millimetre quantisation and a modelled valid range of 1–100 mm. No model settings are added to the embedded firmware.

The sensor model returns transaction outcomes and register values; it does not emulate the I²C electrical bus or the Pololu startup register table. The motor model does not emulate load-dependent torque, L298N electrical behaviour or gravity. The UART approximates the 63-byte software buffer and uses a real OS PTY; it does not reproduce on-wire baud timing, USB latency, or DTR-triggered reset. Reset is an explicit plant action. Timer expiry uses the production timer tick logic with fake GPIO followed by AVR binary checks described in the verification report.

Run the complete hardware-independent suite with `bash test/verify.sh`. Use `bash test/run-functional.sh` for the plant, actual Python clients and original-baseline probes alone. The deterministic endurance run can also be executed as `/tmp/virtual-lifter --cycles 3000` with a tracking profile. It records a fixed seed and the last 32 events if an assertion fails.

## Commissioning plant and adverse profiles

The current plant uses a 7,500-count stroke derived from the approximate 75 mm stroke and the provisional 100 counts/mm conversion. Nominal speed is proportional to PWM and anchored at 925 counts/s at PWM 165. Acceleration, breakaway, coast, asymmetry, backlash, noise and latency are assumed models. The nominal coast constant is 22 ms, selected to produce several to tens of counts of residual travel at the modeled speed. The nominal passive friction floor arrests unpowered motion below 0.008 counts/ms. Setting `coast-floor 0` exposes long exponential tails. With that setting the development sweep found a late encoder tick which correctly invalidated a home candidate. No fixed ToF bias is applied by default. Plant noise is quantised with the measured distance and uses a deterministic bounded random process. The historic comparator profiles retain their old stroke, scale and speed.

Plant control commands accept values in counts, ms, PWM units or millimetres as indicated.

| Controls | Model |
|---|---|
| `position`, `obstruction`, `stall` | Initial carriage position, upper-seek obstruction and instantaneous jam |
| `pace`, `negative-scale`, `accel`, `coast`, `coast-floor` | Speed multipliers and first-order drive/coast time constants |
| `minimum-pwm`, `breakaway`, `backlash` | Running/starting thresholds and lost carriage travel on reversal |
| `encoder`, `encoder-jump`, `reverse`, `reverse-drive` | Frozen counts, offset discontinuity, reversed encoder, reversed drive |
| `surface`, `bias`, `noise`, `latency` | Surface datum, bias, nominal noise scale and virtual conversion time |
| `sensor`, `missing`, `bus`, `freeze-range` | Invalid range, absent sensor, bus failure, or repeated same value in otherwise successful conversions |
| `pause`, `reset`, close the UART | Missing foreground servicing, controller reset or communication lease loss |

Repeated successful register reads can carry an unresponsive range value. The controller detects the resulting lack of tracking convergence when driven outside the deadband. Omission of the sensor task is separately used in the scripted stale-data test. A failed bus in the plant returns an injected error and does not emulate the electrical I²C bus or AVR Wire interruption.

`test/run-functional.sh` runs eight homing cases, a frozen-range adverse case and the seeded randomized operating cycles before exercising real Python clients through PTYs. The seeded cycles sweep speed scale 0.85–1.00, coast constant 15–28 ms, backlash 0–17 counts, downward speed scale 0.90–1.10, noise scale 0.15–0.45 mm and latency 10–34 ms. The homing sweep also covers 60% and 75% nominal speed. These are bounded sensitivity tests, with further combinations available through the plant controls. The cycle output counts powered ticks and drive-disabled ticks during moves. Those measures establish that the lifecycle tests exercise motion and quiet intervals independently of the broad command fuzzer.
