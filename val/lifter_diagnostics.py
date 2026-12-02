#!/usr/bin/env python3
"""Decode and inspect the lifter's binary UART protocol."""
import argparse
import queue
import struct
import threading
import time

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
    0x28: "Encoder discontinuity or counter saturation", 0x30: "Fresh distance stream lost",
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
    "stop": 6, "status": 7, "clear": 8, "standoff": 9, "ping": 16, "confirm": 17,
}
PAGES = (
    "Firmware version", "Encoder", "Recent displacement", "Target", "Sample age",
    "Operation elapsed", "Motor PWM", "State transitions", "Fault occurrences",
    "Fault encoder", "Fault displacement", "Fault target", "Fault elapsed",
    "Fault sample age", "Fault PWM", "CRC failures", "Malformed frames", "Dropped TX frames",
    "Last accepted motion sequence",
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
    if page in (1, 13):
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
    try:
        while True:
            inbox.put(input())
    except (EOFError, KeyboardInterrupt):
        inbox.put("quit")


def run(port, console):
    parser = Parser()
    inbox = queue.Queue()
    if console:
        print("Console commands: " + ", ".join(COMMANDS) + ", diagnostics, quit")
        threading.Thread(target=console_reader, args=(inbox,), daemon=True).start()
    requests = [18] + list(range(18))
    pending = None
    sequence = 0
    motion_sequence = None
    awaiting_motion = None
    next_tx = time.monotonic() + 2.0  # Nano USB serial commonly resets on open.
    next_ping = next_tx
    next_transition_poll = next_tx + 1.0
    last_transition = None
    ping_sequence = None
    try:
        while True:
            for command, reply, value, flags in parser.feed(port.read(64)):
                if command == 0x8A and pending and reply == pending[0]:
                    if pending[1] == 18:
                        motion_sequence = value if flags else 0
                        awaiting_motion = None
                    if pending[1] != 7 or (value, flags) != last_transition:
                        print(diagnostic(pending[1], value, flags), flush=True)
                    if pending[1] == 7:
                        last_transition = value, flags
                    pending = None
                elif command == 0x80 and reply == ping_sequence:
                    ping_sequence = None
                else:
                    if awaiting_motion and reply == awaiting_motion[0] and command in (0x80, 0x81):
                        if command == 0x80:
                            motion_sequence = reply
                        awaiting_motion = None
                    line = describe(command, reply, value, flags)
                    if line:
                        print(line, flush=True)
                    if command == 0x85:
                        requests = list(SNAPSHOT_PAGES)
            now = time.monotonic()
            if pending and now >= pending[2]:
                print(f"No reply for diagnostic page {pending[1]}", flush=True)
                pending = None
            if awaiting_motion and now >= awaiting_motion[1]:
                print("Motion reply missing. Querying the controller sequence.", flush=True)
                awaiting_motion = None
                motion_sequence = None
                requests.insert(0, 18)
            if now < next_tx:
                continue
            try:
                line = inbox.get_nowait()
            except queue.Empty:
                line = ""
            if line == "quit":
                return
            if line == "diagnostics":
                requests = [18] + list(range(18))
            elif line:
                try:
                    name, *args = line.split()
                    command = COMMANDS[name]
                    expected = name in ("absolute", "relative", "standoff", "confirm")
                    if len(args) != int(expected):
                        raise ValueError
                    value = int(args[0]) if expected else 0
                    if name == "confirm" and not 0 <= value <= 255:
                        raise ValueError
                    command_sequence = sequence
                    if command <= 4:
                        if motion_sequence is None or awaiting_motion:
                            print("Wait for the outstanding motion or sequence reply.", flush=True)
                            continue
                        command_sequence = (motion_sequence + 1) % 256
                        awaiting_motion = command_sequence, now + 0.6
                    elif sequence == (motion_sequence or 0) or (
                            awaiting_motion and sequence == awaiting_motion[0]):
                        sequence = (sequence + 1) % 256
                        command_sequence = sequence
                    if name == "confirm":
                        command_sequence, value = value, 0
                    port.write(encode(command, command_sequence, value))
                    sequence = (sequence + 1) % 256
                    next_tx = now + 0.03
                    continue
                except (KeyError, ValueError, struct.error):
                    print("Invalid command or argument.", flush=True)
            if awaiting_motion and sequence == awaiting_motion[0]:
                sequence = (sequence + 1) % 256
            if console and now >= next_ping:
                # Control and diagnostic sequences are separate from the motion sequence.
                ping_sequence = sequence
                port.write(encode(COMMANDS["ping"], sequence))
                sequence = (sequence + 1) % 256
                next_ping = now + 0.4
                next_tx = now + 0.03
            elif requests and pending is None:
                page = requests.pop(0)
                port.write(encode(0x12, sequence, page))
                pending = sequence, page, now + 0.45
                sequence = (sequence + 1) % 256
                next_tx = now + 0.03
            elif pending is None and not requests:
                if not console:
                    return
                if now >= next_transition_poll:
                    requests.append(7)
                    next_transition_poll = now + 0.5
    finally:
        if console:
            port.write(encode(COMMANDS["stop"], sequence))


def main():
    arguments = argparse.ArgumentParser(description=__doc__)
    arguments.add_argument("port")
    arguments.add_argument("--console", action="store_true",
                           help="Enable interactive commands and send a keepalive")
    args = arguments.parse_args()
    try:
        import serial
    except ImportError:
        arguments.error("pyserial is required to open the UART")
    try:
        with serial.Serial(args.port, 115200, timeout=0.03, write_timeout=0.2) as port:
            run(port, args.console)
    except KeyboardInterrupt:
        pass
    except serial.SerialException as error:
        arguments.exit(1, f"Serial error: {error}\n")


if __name__ == "__main__":
    main()
