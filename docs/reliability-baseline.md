# Reliability baseline

The original firmware is preserved at Git commit `4621f8c`. Baseline checks used PlatformIO 6.2.0, Atmel AVR 5.3.0, Arduino AVR 5.4.0 and VL6180X 1.4.0. A clean Nano build used 9,718 of 30,720 flash bytes and 542 of 2,048 static RAM bytes. Nine Unity and three Python tests passed. Unity was also run directly with the host compiler. The only clean target-build warnings came from unused parameters in the Arduino core.

| State | Entry and permitted exits in the baseline |
|---|---|
| Idle | Successful setup, STOP, completed move/home, or clear fault. HOME, jog, survey, referenced move and tracking each have a separate set of commissioning gates. Startup can schedule homing and tracking. |
| Homing | HOME or optional startup. Seek, settle, backoff, settle. Success enters Idle and sets zero, errors enter Fault, STOP enters Idle. |
| Moving | Absolute, relative, commissioning jog or survey. Target completion and STOP enter Idle. Limit, progress and time failures enter Fault. |
| Tracking | START_TRACKING or optional startup with home and fresh sensor. Bounded point moves alternate with settling and sampling. STOP or STOP_TRACKING enters Idle. Sensor loss, divergence, limits and move failures enter Fault. |
| Fault | Initialisation or runtime failure. STOP holds Fault. CLEAR_FAULT returns to Idle and invalidates home, with sensor reinitialisation required for startup sensor failure. |
| Stopping | Reserved protocol value. No normal entry or processing. |

All motion gates and automatic startup flags are off at HEAD. The fixed ten-byte CRC protocol has no heartbeat, sequence admission policy, incomplete-frame expiry or bounded best-effort transmit. The logger and commissioning scripts use the shared 8-bit sequence as a response correlation token. The untracked validation scripts/logs are local evidence and are not part of the versioned baseline.

The audit confirmed that the motor timeout is cooperative, travel survey lacks command arbitration, reverse motion refreshes progress, active tracking ignores invalid samples and stationary homing seek can still establish zero. The source also retains pre-loss samples through a sensor validity gap, uses an absolute settle deadline, and reports a motor watchdog whose loop cannot run if Wire blocks. Host tests substitute sensor, motor and homing logic, so their original coverage cannot prove those paths.

Physical unknowns include bridge enable and coast through reset, installed bootloader, encoder polarity and maximum legitimate count rate, friction and intermediate obstruction signatures, end-stop clearance, sensor range on the intended surface, motor current, thermal margin and actual STOP latency. Existing counts, polarity placeholders and PWM values are preserved as calibration inputs.
