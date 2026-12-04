#!/usr/bin/env python3
"""Decode and inspect the lifter's binary UART protocol."""
import argparse
import csv
from datetime import datetime, timezone
from collections import deque
from contextlib import nullcontext
import os
import queue
import struct
import threading
import time
import sys

STATES = ("Idle", "Homing", "Moving", "Tracking", "Reserved", "Fault", "Home candidate")
FAULTS = {
    0x00: "No fault", 0x01: "Invalid homing configuration",
    0x02: "Homing seek made insufficient initial progress",
    0x03: "Homing seek moved in reverse", 0x04: "Homing seek timed out or exceeded its envelope",
    0x05: "Backoff made insufficient initial progress", 0x06: "Backoff moved in reverse",
    0x07: "Backoff stalled", 0x08: "Backoff timed out",
    0x09: "Home candidate changed or zeroing failed", 0x10: "Sensor initialisation failed",
    0x20: "Move stalled", 0x21: "Move timed out", 0x22: "Software travel limit violated",
    0x23: "Motor command expired", 0x24: "Move progressed in the wrong direction",
    0x25: "Timer 2 disabled the PWM output after control-loop servicing stopped",
    0x26: "Communication lease expired", 0x27: "Invalid controller state",
    0x28: "Encoder discontinuity or counter saturation",
    0x29: "Movement failed to settle within its bounds", 0x30: "Fresh distance stream lost",
    0x31: "Tracking needs motion beyond its software limit",
    0x32: "Tracking corrections failed to converge",
}
NACKS = {
    1: "Bad CRC", 2: "Unsupported command", 3: "Invalid state or recovery prerequisite",
    4: "Home reference required", 5: "Value outside allowed range", 6: "Busy",
    7: "Commissioning gate closed", 8: "Fresh distance data required",
    9: "Duplicate or out-of-order motion sequence",
}
COMMANDS = {
    "home": 1, "absolute": 2, "relative": 3, "track": 4, "hold": 5,
    "stop": 6, "status": 7, "clear": 8, "standoff": 9,
    "telemetry-on": 10, "telemetry-off": 11, "ping": 16, "confirm": 17,
}
PAGES = (
    "Firmware version", "Encoder", "Recent displacement", "Target", "Sample age",
    "Operation elapsed", "Motor PWM", "State transitions", "Fault occurrences",
    "Fault encoder", "Fault displacement", "Fault target", "Fault elapsed",
    "Fault sample age", "Fault PWM", "CRC failures", "Malformed frames", "Dropped TX frames",
    "Last accepted motion sequence", "Last command value", "Last command result",
    "Provisional encoder counts/mm", "Last move cutoff encoder", "Target standoff (mm)",
)
SNAPSHOT_PAGES = range(9, 15)


def crc8(data):
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ (0x07 if crc & 0x80 else 0)) & 0xFF
    return crc


def encode(command, sequence, value=0):
    body = struct.pack("<BBiB", command, sequence, value, 0)
    return b"\xaa" + body + bytes((crc8(body), 0x55))


class Parser:
    def __init__(self):
        self.buffer = bytearray()

    def feed(self, data):
        self.buffer.extend(data)
        while self.buffer:
            start = self.buffer.find(b"\xaa")
            if start < 0:
                self.buffer.clear()
                return
            del self.buffer[:start]
            if len(self.buffer) < 10:
                return
            frame = self.buffer[:10]
            if frame[9] == 0x55 and crc8(frame[1:8]) == frame[8]:
                del self.buffer[:10]
                yield struct.unpack("<BBiB", frame[1:8])
            else:
                del self.buffer[0]


def fault_name(code):
    return FAULTS.get(code, f"Unknown fault ({code:#04x})")


def state_name(state):
    return STATES[state] if state < len(STATES) else f"Unknown state ({state})"


def command_name(code):
    return next((name for name, command in COMMANDS.items() if command == code), "none/unknown")


def flags_text(flags):
    return ", ".join(f"{name}={'yes' if flags & bit else 'no'}"
                     for bit, name in ((1, "homed"), (2, "sample valid"), (4, "fresh"),
                                       (8, "link lease stale")))


def diagnostic(page, value, flags):
    if page == 0:
        version = f"{value >> 16}.{(value >> 8) & 255}.{value & 255}"
        names = [name for bit, name in enumerate(("power-on", "external", "brown-out", "watchdog"))
                 if flags & (1 << bit)]
        return f"Firmware {version}, reset flags {flags:#04x} ({', '.join(names) or 'unavailable'})"
    note = ""
    if page == 18 and not flags:
        return f"{PAGES[page]}: none"
    if page == 19:
        note = command_name(flags)
    elif page == 20:
        if flags == 0xFF:
            return "Last command result: none"
        note = "accepted" if not flags else NACKS.get(flags, "unknown rejection")
    elif page in (1, 13):
        note = flags_text(flags)
    elif page in (2, 10):
        note = state_name(flags)
    elif page in (3, 11):
        note = f"command {command_name(flags)}"
    elif page == 4:
        note = f"range status {flags:#04x}"
    elif page in (5, 12):
        note = f"operation sequence {flags}"
    elif page in (6, 14):
        note = {0: "stopped", 1: "positive", 255: "negative"}.get(flags, "unknown direction")
    elif page == 7:
        note = f"{state_name(flags >> 4)} → {state_name(flags & 15)}"
    elif page in (8, 9):
        note = fault_name(flags)
    unit = " ms" if page in (4, 5, 12, 13) else ""
    return f"{PAGES[page]}: {value}{unit}" + (f" ({note})" if note else "")


def describe(command, sequence, value, flags):
    if command == 0x81:
        return f"Rejected [{sequence}]: {NACKS.get(flags, f'unknown reason {flags:#04x}')}"
    if command == 0x82:
        return f"{state_name(flags)}, encoder {value}"
    if command == 0x85:
        return f"Fault [{sequence}]: {fault_name(flags)}, encoder {value}"
    if command == 0x89:
        return (f"Reference candidate [{sequence}] at encoder {value}. "
                f"After independently verifying the physical reference, enter confirm {sequence}.")
    names = {0x80: "Acknowledged", 0x83: "Home confirmed", 0x84: "Move completed"}
    if command in names:
        return f"{names[command]} [{sequence}], value {value}"
    return None


def console_reader(inbox):
    pending = bytearray()
    try:
        while data := os.read(sys.stdin.fileno(), 256):
            pending.extend(data)
            while b"\n" in pending:
                line, _, remainder = pending.partition(b"\n")
                pending = bytearray(remainder)
                text = line.decode(errors="replace").strip()
                inbox.put(text)
                if text == "quit":
                    return
    except (OSError, KeyboardInterrupt):
        pass
    if pending:
        inbox.put(pending.decode(errors="replace").strip())
    inbox.put("quit")


def recovery(code):
    if code == 0x10:
        return "Restore the sensor or I²C bus, then clear the fault."
    if code == 0x30:
        return "Restore a fresh distance stream, then clear the fault and re-home."
    if code == 0x26:
        return "Restore communication, clear the fault and start a new operation."
    if 1 <= code <= 9:
        return "Inspect the homing path and reference before clearing and trying again."
    return "Inspect the fault snapshot and mechanism before clearing and re-homing."


class Rejected(ValueError):
    pass


CSV_FIELDS = (
    "timestamp_utc", "elapsed_s", "record", "sample_sequence", "controller_state",
    "homed", "distance_mm", "distance_valid", "distance_fresh", "encoder_counts",
    "encoder_mm", "target_standoff_mm", "standoff_error_mm", "sensor_diagnostic_raw",
    "sensor_diagnostic_flags", "motion_sequence", "event_encoder_counts", "fault_code",
    "detail",
)


class CsvLog:
    """Keep file writes off the UART thread, with bounded buffering."""
    def __init__(self, stream):
        self.pending = queue.Queue(maxsize=1024)
        self.started = time.monotonic()
        self.dropped = 0
        self.error = None
        self.worker = threading.Thread(target=self.write, args=(stream,), daemon=True)
        self.worker.start()

    def write(self, stream):
        try:
            writer = csv.DictWriter(stream, CSV_FIELDS)
            writer.writeheader()
            while (row := self.pending.get()) is not None:
                writer.writerow(row)
                stream.flush()
        except OSError as error:
            self.error = error

    def row(self, record, **values):
        return dict(timestamp_utc=datetime.now(timezone.utc).isoformat(timespec="milliseconds"),
                    elapsed_s=f"{time.monotonic() - self.started:.3f}", record=record, **values)

    def record(self, record, **values):
        if self.error:
            return
        try:
            if self.dropped:
                self.pending.put_nowait(self.row("logger_overflow", detail=self.dropped))
                self.dropped = 0
            self.pending.put_nowait(self.row(record, **values))
        except queue.Full:
            self.dropped += 1

    def close(self):
        rows = [self.row("logger_overflow", detail=self.dropped)] if self.dropped else []
        for row in [*rows, None]:
            while self.worker.is_alive():
                try:
                    self.pending.put(row, timeout=0.1)
                    break
                except queue.Full:
                    continue
        self.worker.join()
        if self.error:
            raise self.error


class Telemetry:
    """Assemble ordered Protocol 2 triplets and report host-side stream gaps."""
    def __init__(self, record, show):
        self.record = record
        self.show = show
        self.pending = []
        self.previous = None
        self.received_at = 0
        self.activity = None
        self.stale = False
        self.enabled = False
        self.monitor = False
        self.next_display = 0
        self.scale = None
        self.target = None

    def reset(self, enabled, now):
        self.flush()
        self.previous = None
        self.enabled = enabled
        self.activity = now
        self.stale = False

    def flush(self):
        if self.pending:
            self.record("incomplete", sample_sequence=self.pending[0][1],
                        detail=f"{len(self.pending)}/3 packets")
        self.pending.clear()

    def tick(self, now):
        if self.pending and now - self.received_at >= 0.25:
            self.flush()
        if self.enabled and not self.stale and now - self.activity >= 1.0:
            self.stale = True
            self.record("stream_stale")
            if self.monitor:
                self.show("Telemetry stream stale")

    def feed(self, frame, now):
        code, sequence, _, _ = frame
        if code == 0x86:
            self.flush()
            self.received_at = now
            if self.previous is not None and sequence != (self.previous + 1) % 256:
                self.record("sequence_gap", sample_sequence=sequence,
                            detail=f"previous {self.previous}")
            self.previous = sequence
            self.pending.append(frame)
            return
        if (not self.pending or self.pending[0][1] != sequence or
                code != 0x86 + len(self.pending) or now - self.received_at >= 0.25):
            self.flush()
            self.record("orphan_packet", sample_sequence=sequence, detail=f"{code:#04x}")
            return
        self.pending.append(frame)
        if len(self.pending) != 3:
            return
        (_, _, distance, flags), (_, _, encoder, state), (_, _, raw, diagnostic_flags) = self.pending
        self.pending.clear()
        if self.stale:
            self.record("stream_resumed")
            if self.monitor:
                self.show("Telemetry stream resumed")
        self.activity = now
        self.stale = False
        valid = bool(flags & 0x80)
        controller_state = state_name(state & 15)
        self.record("sample", sample_sequence=sequence, controller_state=controller_state,
                    homed=int(bool(flags & 0x10)) if flags & 0x40 else None,
                    distance_mm=distance if valid else None, distance_valid=int(valid),
                    distance_fresh=int(bool(flags & 0x20)) if flags & 0x40 else None,
                    encoder_counts=encoder, encoder_mm=encoder / self.scale if self.scale else None,
                    target_standoff_mm=self.target,
                    standoff_error_mm=self.target - distance if valid and self.target is not None else None,
                    sensor_diagnostic_raw=raw, sensor_diagnostic_flags=diagnostic_flags)
        if self.monitor and now >= self.next_display:
            measurement = f"{distance} mm" if valid else "INVALID"
            self.show(f"ToF: {measurement} | Encoder: {encoder} counts | State: {controller_state}")
            self.next_display = now + 0.5


class Session:
    """Single UART owner. Polling, requests, and asynchronous events share one parser."""
    def __init__(self, port, emit=print, keepalive=False, logger=None):
        self.port = port
        self.emit = emit
        self.keepalive = keepalive
        self.parser = Parser()
        self.events = deque(maxlen=64)
        self.sequence = 0
        self.heartbeat = None
        self.next_ping = time.monotonic()
        self.fault_pending = False
        self.page_count = 19
        self.record = logger.record if logger else self.discard_record
        self.telemetry = Telemetry(self.record, emit)

    @staticmethod
    def discard_record(record, **values):
        pass

    def next_sequence(self):
        self.sequence = (self.sequence + 1) % 256
        return self.sequence

    def send(self, command, sequence, value=0):
        self.port.write(encode(command, sequence, value))

    def poll(self, reserved=None):
        now = time.monotonic()
        if self.keepalive and now >= self.next_ping:
            # Send the heartbeat after a request frame has had time to be drained.
            self.heartbeat = 255 if reserved != 255 else 254
            self.send(16, self.heartbeat)
            self.next_ping = now + 0.30
        for frame in self.parser.feed(self.port.read(64)):
            command, sequence, value, flags = frame

            if 0x86 <= command <= 0x88:
                self.telemetry.feed(frame, time.monotonic())
            if command in (0x80, 0x81) and sequence == self.heartbeat and sequence != reserved:
                continue
            if command in (0x83, 0x84, 0x85, 0x89):
                self.events.append(frame)
                message = describe(*frame)
                self.record("event", motion_sequence=sequence, event_encoder_counts=value,
                            fault_code=flags if command == 0x85 else None, detail=message)
                self.emit(message)
            if command == 0x85:
                self.emit(recovery(flags))
                self.fault_pending = True
            yield frame
        self.telemetry.tick(time.monotonic())

    def exchange(self, command, value=0, sequence=None, timeout=1.0, announce=True):
        sequence = self.next_sequence() if sequence is None else sequence
        # Drain recognized events and service an overdue heartbeat before sending the request.
        list(self.poll())
        self.send(command, sequence, value)
        if announce:
            self.emit(f"Sent {command_name(command)} [{sequence}], value {value}")
        self.next_ping = max(self.next_ping, time.monotonic() + 0.045)
        expected = {7: 0x82, 18: 0x8A}.get(command, 0x80)
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            for frame in list(self.poll(sequence)):
                code, reply, returned, flags = frame
                if reply != sequence:
                    continue
                if code == 0x81:
                    message = describe(*frame)
                    self.emit(message)
                    raise Rejected(message)
                if code == expected:
                    if announce:
                        self.emit(describe(*frame))
                    return frame
        raise TimeoutError(f"No reply to {command_name(command)} [{sequence}]")

    def query(self, page):
        return self.exchange(18, page, announce=False)[2:]

    def handshake(self):
        control_owner = self.keepalive
        self.keepalive = False
        value, flags = self.query(0)
        if value >> 16 != 2:
            raise ValueError(f"Expected Protocol 2, received firmware version {value >> 16}")
        self.page_count = len(PAGES) if value >= 0x020101 else (21 if value >= 0x020100 else 19)
        self.emit(diagnostic(0, value, flags))
        if control_owner:
            _, _, _, state = self.exchange(COMMANDS["status"], announce=False)
            if state in (1, 2, 3, 6):
                self.emit("Stopping the previous operation before taking control.")
                self.command("stop")
        self.keepalive = control_owner

    def command(self, name, value=0):
        command = COMMANDS[name]
        if command <= 4:
            previous, seen = self.query(18)
            sequence = ((previous if seen else 0) + 1) % 256
            self.events.clear()
        elif name == "confirm":
            if not 0 <= value <= 255:
                raise ValueError("Confirmation requires the HOME sequence")
            sequence, value = value, 0
        else:
            sequence = self.next_sequence()
        self.exchange(command, value, sequence)
        if name in ("telemetry-on", "telemetry-off"):
            self.telemetry.reset(name == "telemetry-on", time.monotonic())
        elif name == "standoff":
            self.telemetry.target = value
        return sequence

    def terminal(self, sequence, expected, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            for frame in self.events:
                if frame[1] == sequence and frame[0] in (expected, 0x85):
                    self.events.remove(frame)
                    if frame[0] == 0x85:
                        raise Rejected(fault_name(frame[3]))
                    return frame
            list(self.poll())
        raise TimeoutError("No completion event")

    def diagnostics(self, pages):
        for page in pages:
            self.emit(diagnostic(page, *self.query(page)))
        self.fault_pending = False


def run(port, console, emit=print, boot_delay=2.0, logger=None):
    time.sleep(boot_delay)
    session = Session(port, emit, keepalive=console, logger=logger)
    session.handshake()
    session.diagnostics(range(1, session.page_count))
    if not console:
        return
    if session.page_count >= 24:
        session.telemetry.scale = session.query(21)[0]
        session.telemetry.target = session.query(23)[0]
    if logger:
        session.command("telemetry-on")
    inbox = queue.Queue()
    emit("Console commands: " + ", ".join(COMMANDS) + ", diagnostics, monitor, quit")
    threading.Thread(target=console_reader, args=(inbox,), daemon=True).start()
    next_transition = time.monotonic()
    last_transition = None
    try:
        while True:
            list(session.poll())
            try:
                line = inbox.get_nowait()
            except queue.Empty:
                line = ""
            if line == "quit":
                return
            try:
                if line == "monitor":
                    session.telemetry.monitor = not session.telemetry.monitor
                    if session.telemetry.monitor:
                        if not session.telemetry.enabled:
                            session.command("telemetry-on")
                        emit("Live monitor enabled")
                    else:
                        emit("Live monitor disabled")
                elif line == "diagnostics":
                    session.diagnostics(range(session.page_count))
                elif line:
                    name, *args = line.split()
                    needs_value = name in ("absolute", "relative", "standoff", "confirm")
                    if name not in COMMANDS or len(args) != int(needs_value):
                        raise ValueError("Invalid command or argument")
                    session.command(name, int(args[0]) if needs_value else 0)
                elif session.fault_pending:
                    session.diagnostics(SNAPSHOT_PAGES)
                elif time.monotonic() >= next_transition:
                    state = session.query(7)
                    if state != last_transition:
                        emit(diagnostic(7, *state))
                        last_transition = state
                    next_transition = time.monotonic() + 0.5
            except Rejected:
                pass
            except (ValueError, TimeoutError, struct.error) as error:
                emit(str(error))
    finally:
        session.send(COMMANDS["stop"], session.next_sequence())
        session.telemetry.flush()


def follow(path):
    with open(path, encoding="utf-8") as stream:
        while True:
            line = stream.readline()
            if line:
                print(line, end="", flush=True)
            else:
                time.sleep(0.1)


def main():
    arguments = argparse.ArgumentParser(description=__doc__)
    arguments.add_argument("port", nargs="?")
    arguments.add_argument("--console", action="store_true")
    arguments.add_argument("--events", help="Append decoded events for read-only observers")
    arguments.add_argument("--csv", help="Record telemetry and motion events to a new CSV file")
    arguments.add_argument("--follow", help="Observe another client's events without opening the UART")
    arguments.add_argument("--boot-delay", type=float, default=2.0)
    args = arguments.parse_args()
    if args.follow:
        try:
            follow(args.follow)
        except KeyboardInterrupt:
            pass
        return
    if args.csv and not args.console:
        arguments.error("--csv requires --console")
    if not args.port:
        arguments.error("provide a serial port or --follow")
    try:
        import serial
    except ImportError:
        arguments.error("pyserial is required to open the UART")
    try:
        log = open(args.events, "a", encoding="utf-8") if args.events else nullcontext()
        with log as stream, serial.Serial(args.port, 115200, timeout=0.02,
                                         write_timeout=0.2, exclusive=True) as port:
            def emit(line):
                print(line, flush=True)
                if stream:
                    print(line, file=stream, flush=True)

            if args.csv:
                with open(args.csv, "x", encoding="utf-8", newline="") as csv_stream:
                    logger = CsvLog(csv_stream)
                    try:
                        run(port, args.console, emit, args.boot_delay, logger)
                    finally:
                        logger.close()
            else:
                run(port, args.console, emit, args.boot_delay)
    except KeyboardInterrupt:
        pass
    except (serial.SerialException, OSError, ValueError, TimeoutError) as error:
        arguments.exit(1, f"Serial error: {error}\n")


if __name__ == "__main__":
    main()
