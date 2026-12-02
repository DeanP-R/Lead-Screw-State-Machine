#!/usr/bin/env python3
"""Run a Protocol 2 command with progress, keepalive and decoded results."""
import argparse
from contextlib import nullcontext
import queue
import threading
import time

from lifter_diagnostics import COMMANDS, Rejected, Session, console_reader, recovery

ALIASES = {
    "move-absolute": "absolute", "move-relative": "relative", "start-tracking": "track",
    "stop-tracking": "hold", "clear-fault": "clear", "confirm-home": "confirm",
}


def main():
    import serial

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("command", choices=sorted(COMMANDS.keys() | ALIASES.keys()))
    parser.add_argument("--port", default="/dev/ttyUSB0")
    parser.add_argument("--value", type=int, default=0)
    parser.add_argument("--sequence", type=int, help="Candidate sequence for confirm-home")
    parser.add_argument("--timeout", type=float, default=20.0)
    parser.add_argument("--duration", type=float, help="Tracking duration in seconds")
    parser.add_argument("--confirm", action="store_true",
                        help="Keep HOME alive and prompt for independent reference confirmation")
    parser.add_argument("--boot-delay", type=float, default=2.0)
    parser.add_argument("--events", help="Append decoded events for read-only observers")
    args = parser.parse_args()
    name = ALIASES.get(args.command, args.command)
    if args.sequence is not None and name != "confirm":
        parser.error("--sequence identifies a HOME candidate; motion sequencing is automatic")
    value = args.sequence if name == "confirm" and args.sequence is not None else args.value
    logfile = open(args.events, "a", encoding="utf-8") if args.events else nullcontext()

    try:
        with logfile as stream, serial.Serial(args.port, 115200, timeout=0.02,
                                              write_timeout=0.2, exclusive=True) as port:
            def emit(line):
                print(line, flush=True)
                if stream:
                    print(line, file=stream, flush=True)

            time.sleep(args.boot_delay)
            session = Session(port, emit, keepalive=name in ("home", "track", "absolute", "relative"))
            session.handshake()
            incomplete = False
            try:
                sequence = session.command(name, value)
                if name in ("absolute", "relative", "home"):
                    incomplete = True
                    session.terminal(sequence, 0x89 if name == "home" else 0x84, args.timeout)
                    if name == "home":
                        if not args.confirm:
                            emit("Candidate will be discarded. Use --confirm or the persistent console.")
                            return 2
                        inbox = queue.Queue()
                        emit("Type confirm only after independently verifying the reference.")
                        threading.Thread(target=console_reader, args=(inbox,), daemon=True).start()
                        deadline = time.monotonic() + args.timeout
                        while time.monotonic() < deadline:
                            list(session.poll())
                            try:
                                answer = inbox.get_nowait()
                            except queue.Empty:
                                continue
                            if answer != "confirm":
                                return 2
                            session.command("confirm", sequence)
                            session.terminal(sequence, 0x83, args.timeout)
                            incomplete = False
                            break
                        else:
                            raise TimeoutError("Reference confirmation expired")
                    else:
                        incomplete = False
                elif name == "status":
                    _, code = session.query(8)
                    if code:
                        session.diagnostics(range(8, 15))
                        emit(recovery(code))
                elif name == "track":
                    incomplete = True
                    deadline = time.monotonic() + (args.duration if args.duration is not None else float("inf"))
                    while time.monotonic() < deadline:
                        list(session.poll())
                        if session.fault_pending:
                            raise Rejected("Tracking entered Fault")
                    session.command("hold")
                    incomplete = False
            except Rejected:
                if session.fault_pending:
                    session.diagnostics(range(8, 15))
                return 1
            finally:
                if incomplete:
                    session.send(COMMANDS["stop"], session.next_sequence())
        return 0
    except KeyboardInterrupt:
        return 130
    except (serial.SerialException, OSError, ValueError, TimeoutError) as error:
        parser.exit(1, f"Serial error: {error}\n")


if __name__ == "__main__":
    raise SystemExit(main())
