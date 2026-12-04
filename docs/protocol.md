# Protocol 2 wire format and firmware 2.1.1

## Frame

All commands and responses use 10 bytes at 115,200 baud:

| Offset | Field |
|---:|---|
| 0 | Start `0xAA` |
| 1 | Command/response |
| 2 | Sequence byte |
| 3–6 | Signed 32-bit value, little-endian |
| 7 | Flags |
| 8 | CRC-8 over offsets 1–7, polynomial `0x07`, initial `0x00` |
| 9 | End `0x55` |

## Commands

| ID | Command | Value |
|---:|---|---|
| `01` | HOME | ignored |
| `02` | MOVE_ABSOLUTE | encoder counts |
| `03` | MOVE_RELATIVE | signed encoder counts |
| `04` | START_TRACKING | ignored |
| `05` | STOP_TRACKING | ignored |
| `06` | STOP | ignored |
| `07` | GET_STATUS | ignored |
| `08` | CLEAR_FAULT | ignored |
| `09` | SET_STANDOFF | millimetres |
| `0A` | ENABLE_TELEMETRY | ignored |
| `0B` | DISABLE_TELEMETRY | ignored |
| `10` | PING | ignored; renews the communication lease |
| `11` | CONFIRM_HOME | ignored; use the current HOME sequence after independent physical verification |
| `12` | GET_DIAGNOSTIC | page ID, 0–23 |

## Responses and telemetry

| ID | Response | Value | Flags |
|---:|---|---|---|
| `80` | ACK | 0 | 0 |
| `81` | NACK | 0 | reason |
| `82` | STATUS | encoder | state |
| `83` | HOME_COMPLETE | encoder | 0 |
| `84` | MOVE_COMPLETE | encoder | 0 |
| `85` | FAULT | encoder | fault code |
| `86` | DISTANCE | mm or `-1` | bit 7 raw valid, bit 6 extended flags present, bit 5 usable/fresh, bit 4 homed, low 4 bits state |
| `87` | ENCODER | counts | low 4 bits state |
| `88` | SENSOR_DIAGNOSTIC | VL6180X scaling/model/timeout/status packing | observed flags (`06` valid, `03` invalid) |
| `89` | HOME_CANDIDATE | unreferenced encoder counts | 0 |
| `8A` | DIAGNOSTIC | requested page value | requested page flags |

When enabled, telemetry is sent every 100 ms in `86`, `87`, `88` order. All three frames share a sample sequence, which increments after the diagnostic frame. This matches `packet_sender_test_autolog.py` and its CSV association logic.

The diagnostic value preserves the observed `0x01B400ss` form: bits 31–24 are the VL6180X range-scaling factor, bits 23–16 are model ID `0xB4`, bit 8 marks an I/O/measurement timeout, and bits 7–0 contain the native `VL6180X_ERROR_*` range status. A normal 1x valid measurement is `0x01B40000`.

NACK reasons `01`–`06` retain their old meanings: bad CRC, unknown command, invalid state, not homed, out of range and busy. Extensions are `07` not commissioned, `08` fresh sensor required and `09` duplicate or out-of-order motion sequence. Older tools display unknown extension text but continue to parse the frame.

## Command ordering and compatibility

Framing, CRC, old IDs and telemetry fields are retained. Firmware 2 requires protocol-aware motion clients. A HOME operation emits HOME_CANDIDATE after backoff. A successful CONFIRM_HOME emits HOME_COMPLETE. Immediate completion of an already-satisfied move and successful home confirmation may emit completion before ACK. Clients should match IDs and sequence bytes without assuming order between synchronous completion and ACK.

Send PING at least every 1.5 seconds while motion or a candidate remains active. A 400 ms cadence leaves scheduling margin. Status, diagnostic and telemetry traffic do not refresh the lease. A fault cannot be cleared by PING. A newly connected motion-capable client queries status and sends STOP for an outstanding operation before starting its own keepalive. STOP has no ordering restriction and takes effect even when its ACK cannot be queued. During a burst, STOP takes precedence and the firmware can reject additional queued commands as Busy. Send one ordinary request at a time, and handle missing responses via status/diagnostic queries. Do not retry a motion by assigning a different sequence until its outcome is known.

HOME, MOVE_ABSOLUTE, MOVE_RELATIVE and START_TRACKING have their own sequence stream. Any first sequence after reset is admissible. Subsequent accepted starts must advance by 1–127 modulo 256. Rejected requests leave the window unchanged. Same-sequence and backward requests get `09`. Other commands correlate responses only. CONFIRM_HOME names the candidate's HOME sequence. Query page 18 after reconnect if the Nano did not reset. This scheme does not authenticate bytes or distinguish frames replayed after a whole sequence rotation or reset.

An incomplete frame expires after 50 ms without another byte observed by the parser. Incorrect CRC produces NACK when TX space permits. Incorrect terminators are counted and resynchronised on the next possible start byte. Discarded noise without a start byte has no packet counter. Full TX drops individual frames, including ACK or telemetry frames. Full UART RX can drop bytes at the Arduino layer; that buffer's overflow is not exposed by the core.

## Diagnostic pages

Request a page with GET_DIAGNOSTIC. A DIAGNOSTIC response echoes the request sequence. Page numbers are implied by the request; issue a single outstanding diagnostic query. Values are signed 32-bit as on the existing wire protocol. Counters saturate at 65,535 and are volatile. States and motor directions match the implementation (direction flags `FF` negative, `00` stopped, `01` positive).

| Page | Value | Flags |
|---:|---|---|
| 0 | Firmware version bytes, currently `0x020101` | Raw MCUSR bits visible after bootloader; zero unavailable |
| 1 | Encoder counts | Health bits |
| 2 | Last observed nonzero encoder displacement | Current state |
| 3 | Last operation target; for HOME the placeholder is zero | Active or last operation command |
| 4 | Age in ms of last range sample, or `-1` | Native range status or `FF` |
| 5 | Elapsed ms since last move/correction or operation start | Operation sequence |
| 6 | Requested applied PWM (0–255) | Commanded direction |
| 7 | Number of state transitions | High nibble previous state, low nibble current state |
| 8 | Number of faults | Current fault code |
| 9 | Fault encoder position | Last fault code; zero means no saved fault |
| 10 | Fault recent encoder displacement | State at fault |
| 11 | Fault target | Command at fault |
| 12 | Fault elapsed ms | Operation sequence |
| 13 | Fault sample age | Health bits at fault |
| 14 | Fault PWM request immediately before fault | Commanded direction at fault |
| 15 | CRC failures | 0 |
| 16 | Malformed and expired partial frames | 0 |
| 17 | TX frames dropped for buffer space | 0 |
| 18 | Last accepted motion sequence | 1 if known after this reset, else 0 |
| 19 | Last actionable command value | Command ID |
| 20 | Last actionable command sequence | 0 accepted, NACK reason rejected, or `FF` if no command recorded |

| 21 | Provisional encoder counts/mm | 0 |
| 22 | Last target cutoff encoder count | Bit 0 move settling in progress |
| 23 | Current configured tracking standoff in mm | 0 |

Pages 21–23 and DISTANCE bits 4–6 are available from firmware 2.1.1. Older firmware leaves those flag bits zero. MOVE_COMPLETE contains the final settled encoder count for a powered move. The cutoff count can be queried separately via page 22 and belongs to the last cutoff, so record it before the next powered move reaches cutoff. Its initial value is zero. Telemetry timestamps from host clients are receive timestamps. A new telemetry sequence can carry the same sensor measurement as the preceding triplet.

Pages 19–20 are available from firmware 2.1.0. GET_STATUS, PING and diagnostic polls do not replace the last actionable command. Admission is recorded even if the reply is dropped for lack of buffer space. The optional `--events` file is written by the UART owner, and `--follow` reads it without touching the serial device.

Health bits are bit 0 confirmed home, bit 1 latest raw range valid, bit 2 fresh usable distance, and bit 3 communication lease stale. Fault pages describe a single latest snapshot. Check page 9 and the occurrence counter if correlating a multi-page read with new faults.

Use `python3 val/lifter_diagnostics.py PORT` for a one-shot diagnostic dump and add `--console` for interactive commands, decoded events and keepalive. The host utility requires pyserial to open a port. Opening the Nano serial port can trigger reset.

Use `--console --csv NEW.csv` to record complete triplets, events, missing sequences, incomplete groups and stream interruptions. CSV displacement uses page 21 and the current encoder origin, including the reset origin of an unhomed commissioning jog. Standoff is read at connection and updated on acknowledged local changes. CSV error is host-known target minus raw distance. PWM, direction and command targets still come from asynchronous diagnostics. Events carry their own motion sequence. Follow a CSV or events file with `--follow FILE` from a second terminal without opening UART.

See the [fault and recovery guide](faults.md) for the complete code reference.
