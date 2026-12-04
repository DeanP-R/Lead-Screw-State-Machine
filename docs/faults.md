# Fault codes and recovery

A latched fault disables output, invalidates home and records a volatile snapshot. STOP leaves the fault latched. Read pages 8–14 before a reset when possible. Successful CLEAR_FAULT returns to Idle with home invalid. For a subsequent referenced move, run supervised HOME and confirm the candidate only after independently identifying the intended reference.

| Code | Fault | Checks before clearing |
|---|---|---|
| 01 | Homing configuration invalid | Verify compile-time direction and phase configuration. Retained legacy code; normal builds reject invalid home direction at compilation. |
| 02 | Homing seek made insufficient initial progress | Check obstruction, already at stop, wiring, encoder and drive. The same code cannot distinguish these causes. |
| 03 | Homing seek reversed | Check encoder and motor polarity and motion against the intended seek direction. |
| 04 | Homing seek exceeded time or distance | Check mechanical travel, feedback and stop location. |
| 05 | Backoff made insufficient initial progress | Check obstruction, drive and encoder. |
| 06 | Backoff reversed | Check polarity and the actual backoff direction. |
| 07 | Backoff stalled | Check for binding and feedback loss. |
| 08 | Backoff exceeded time or coast allowance | Check binding, drive capability and residual motion. |
| 09 | Reference moved or zeroing failed | Recheck physical clearance and encoder settling; repeat supervised reference. |
| 10 | Sensor initialisation failed | Restore the sensor and bus. CLEAR_FAULT attempts initialisation again and rejects continued failure. |
| 20 | Move stalled | Check encoder connection, load and binding. |
| 21 | Move timed out | Check incomplete travel, speed and drive output. |
| 22 | Travel envelope violated | Verify the physical position, reference and clearance before further movement. |
| 23 | Driver command expired | Check control timing and any overlapping timeout. |
| 24 | Move reversed | Check direction, encoder wiring and external motion. |
| 25 | Timer 2 control cutoff | Inspect loop delays, I²C, unexpected interrupt load and snapshot before restarting. |
| 26 | Communication lease expired | Restore the control client and PING cadence. Start a new operation after clearing. |
| 27 | Internal state invalid | Capture the state and firmware version before reset; investigate transition or output corruption. |
| 28 | Encoder discontinuity or saturation | Check noise, wiring, mechanical disturbance and count accuracy. |
| 29 | Movement failed to settle | Check coast, residual encoder activity and final position before clearing and rehoming. |
| 30 | Usable distance stream lost | Restore fresh, consecutive valid data. CLEAR_FAULT rejects recovery until the validity check succeeds. |
| 31 | Tracking correction cannot move inside the travel limits | Inspect standoff, placement, sign and limits. |
| 32 | Tracking failed to converge | Inspect target reachability, feedback sign, sensor surface and mechanics. |

Sensor sample errors during tracking immediately inhibit the current correction. A fresh streak can resume tracking while the controller is still in Tracking and before the fault deadline. Once a fault is latched, recovery requires CLEAR_FAULT and a new operation. A partial/corrupt frame and an unsupported or rejected command do not latch motion faults. Communication loss is detected by the motion lease independently of malformed input.
