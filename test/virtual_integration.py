#!/usr/bin/env python3
"""End-to-end UART integration using Linux PTYs and actual standalone clients."""
import csv
from contextlib import contextmanager, redirect_stdout
import importlib.util
import io
from pathlib import Path
import os
import queue
import re
import subprocess
import sys
import tempfile
import threading
import time

import serial

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "val"))
from lifter_diagnostics import Parser, Rejected, Session, encode


class Process:
    def __init__(self, args):
        self.process = subprocess.Popen(args, cwd=ROOT, stdin=subprocess.PIPE,
                                        stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                        text=True, bufsize=1)
        self.lines = []
        self.queue = queue.Queue()
        threading.Thread(target=self.read, daemon=True).start()

    def read(self):
        for line in self.process.stdout:
            self.lines.append(line.rstrip())
            self.queue.put(line.rstrip())

    def send(self, text):
        self.process.stdin.write(text + "\n")
        self.process.stdin.flush()

    def expect(self, pattern, timeout=7):
        limit = time.monotonic() + timeout
        try:
            while True:
                line = self.queue.get(timeout=max(0, limit - time.monotonic()))
                if re.search(pattern, line):
                    return line
        except queue.Empty:
            raise AssertionError(f"Missing {pattern!r}\n" + "\n".join(self.lines)) from None

    def close(self):
        if self.process.poll() is None:
            self.process.terminate()
        self.process.wait(timeout=5)
        self.process.stdin.close()
        self.process.stdout.close()


@contextmanager
def process(args):
    child = Process(args)
    try:
        yield child
    finally:
        child.close()


@contextmanager
def plant(binary):
    with process([binary, "2.5"]) as child:
        address = child.expect(r"^/dev/pts/")

        def control(command):
            child.send(command)
            fields = child.expect(r"^plant ").split()
            return tuple(float(field) for field in fields[1:])

        yield address, control


def one_shot(port, tool, *args, input=None, expected=0):
    executed = subprocess.run(
        [sys.executable, str(ROOT / "val" / tool), *args, "--port", port, "--boot-delay", "0"],
        input=input, capture_output=True, text=True, timeout=10,
    )
    print(executed.stdout, end="")
    assert executed.returncode == expected, (executed.stdout, executed.stderr)
    return executed.stdout


def run_tracking(binary, events):
    csv_path = events.with_suffix(".csv")
    with plant(binary) as (port, control):
        arguments = [sys.executable, "val/lifter_diagnostics.py", port, "--console",
                     "--csv", str(csv_path),
                     "--events", str(events), "--boot-delay", "0"]
        with process(arguments) as console:
            console.expect(r"Firmware 2\.1\.[01]")
            console.expect("Console commands")
            with process([sys.executable, "val/lifter_diagnostics.py", "--follow", str(events)]) as observer:
                def command(text, response):
                    console.send(text)
                    if text != "diagnostics":
                        sent = console.expect(r"^Sent " + text.split()[0] + r" \[(\d+)\]")
                        if response == "Acknowledged":
                            sequence = re.search(r"\[(\d+)\]", sent).group(1)
                            response += rf" \[{sequence}\]"
                    return console.expect(response)

                command("absolute -100", "Home reference required")
                console.send("home")
                console.expect("Acknowledged")
                line = console.expect("Reference candidate")
                home = re.search(r"\[(\d+)\]", line).group(1)
                assert control("status")[-2:] == (6, 0)
                command(f"confirm {home}", "Home confirmed")
                command("absolute -150", "Move completed")
                command("absolute -25", "Move completed")
                control("surface 16")
                time.sleep(0.22)
                command("track", "Acknowledged")
                time.sleep(1.65)
                status = control("status")
                assert status[-2:] == (3, 1) and abs(status[-3] - 10) <= 2, status
                command("stop", "Acknowledged")
                assert control("status")[-2:] == (0, 1)
                assert command("diagnostics", "Last command result").endswith("(accepted)")

                control("stall 1")
                command("absolute -140", "Acknowledged")
                console.expect("Move stalled")
                console.expect("Fault PWM")
                observer.expect("Fault .*Move stalled")
                observer.expect("Fault PWM")
                control("stall 0")
                command("clear", "Acknowledged")
                assert control("status")[-2:] == (0, 0)

                control("reverse 1")
                command("home", "Acknowledged")
                console.expect("Homing seek moved in reverse")
                console.expect("Fault PWM")
                control("reverse 0")
                command("clear", "Acknowledged")

                control("missing 1")
                control("reset")
                console.expect("Sensor initialisation failed")
                console.expect("Fault PWM")
                command("clear", "Invalid state or recovery prerequisite")
                control("missing 0")
                command("clear", "Acknowledged")
                assert control("status")[-2:] == (0, 0)

                console.send("home")
                line = console.expect("Reference candidate")
                home = re.search(r"\[(\d+)\]", line).group(1)
                command(f"confirm {home}", "Home confirmed")
                command("absolute -200", "Acknowledged")
                control("pause 200")
                console.expect("Timer 2 disabled")
                console.expect("Fault PWM")
                command("clear", "Acknowledged")
                console.send("home")
                line = console.expect("Reference candidate")
                home = re.search(r"\[(\d+)\]", line).group(1)
                command(f"confirm {home}", "Home confirmed")
                control("sensor 1")
                time.sleep(0.15)
                command("track", "Fresh distance data required")
                control("sensor 0")
                time.sleep(0.18)
                command("track", "Acknowledged")
                control("bus 1")
                console.expect("Fresh distance stream lost")
                console.expect("Fault PWM")
                assert control("status")[-2:] == (5, 0)
                control("bus 0")
                time.sleep(0.22)
                command("clear", "Acknowledged")
                console.send("quit")
                assert console.process.wait(timeout=3) == 0, console.lines

        with serial.Serial(port, 115200, timeout=.02, exclusive=True) as uart:
            session = Session(uart, keepalive=False)
            session.handshake()
            session.command("home")
        time.sleep(.8)
        assert control("status")[-2:] == (5, 0)
        output = one_shot(port, "packet_sender_test.py", "status")
        assert "Fault, encoder" in output and "Communication lease expired" in output
        one_shot(port, "serial_command.py", "clear-fault")
        output = one_shot(port, "serial_command.py", "home", "--confirm", input="confirm\n")
        assert "Home confirmed" in output
        output = one_shot(port, "packet_sender_test.py", "move-relative", "--value", "-70")
        assert "Move completed" in output
        control("reset")
        output = one_shot(port, "serial_command.py", "move-absolute", "--value", "-50", expected=1)
        assert "Home reference required" in output


    with csv_path.open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    samples = [row for row in rows if row["record"] == "sample"]
    assert len(samples) >= 20
    assert any(row["homed"] == "1" and row["distance_fresh"] == "1" for row in samples)
    assert any(row["record"] == "event" and row["fault_code"] == "32" for row in rows)
    assert any(row["record"] == "event" and "Move completed" in row["detail"] for row in rows)


def early_reconnect(binary):
    with plant(binary) as (port, control):
        with serial.Serial(port, 115200, timeout=.02, exclusive=True) as uart:
            session = Session(uart, keepalive=True)
            session.handshake()
            session.command("home")
        assert control("status")[-2:] == (1, 0)
        with serial.Serial(port, 115200, timeout=.02, exclusive=True) as uart:
            session = Session(uart, keepalive=True)
            session.handshake()
            assert control("status")[-2:] == (0, 0)


def run_other_profiles(survey, jog, default):
    with plant(survey) as (port, control):
        with serial.Serial(port, 115200, timeout=.02) as uart:
            session = Session(uart, keepalive=True)
            sequence = session.command("home")
            session.terminal(sequence, 0x89, 5)
            session.command("confirm", sequence)
            for value in (-25, -80, -95):
                sequence = session.command("relative", value)
                session.terminal(sequence, 0x84, 2)
            assert control("status")[-2:] == (0, 1)
            try:
                session.command("relative", 10)
            except Rejected as error:
                assert "range" in str(error)
            else:
                raise AssertionError("Upward survey request accepted")
    with plant(jog) as (port, control):
        with serial.Serial(port, 115200, timeout=.02) as uart:
            session = Session(uart, keepalive=True)
            initial = control("status")[1]
            for value in (85, -85):
                sequence = session.command("relative", value)
                result = session.terminal(sequence, 0x84, 2)
                assert abs(result[2] - value) <= 30
            assert abs(control("status")[1] - initial) <= 8
            assert control("status")[-2:] == (0, 0)
    with plant(default) as (port, _):
        assert "Commissioning gate closed" in one_shot(port, "serial_command.py", "home", expected=1)


def original_command(port, expected, request=1, rejections=None):
    with serial.Serial(port, 115200, timeout=.02) as uart:
        parser = Parser()
        uart.write(encode(request, 1))
        deadline = time.monotonic() + 4
        observed = []
        while time.monotonic() < deadline:
            for code, sequence, value, flags in parser.feed(uart.read(64)):
                if sequence != 1:
                    continue
                observed.append((code, flags))
                if code == expected:
                    if rejections is not None:
                        assert flags == rejections, observed
                    return
        raise AssertionError(observed)


def baseline(default, commissioned):
    with plant(default) as (port, _):
        original_command(port, 0x81, rejections=7)
        print("Original default build rejects HOME: commissioning gate closed")
    for action, result, reason in (
            ("status", 0x83, None),
            ("obstruction -500", 0x83, None),
            ("position 0", 0x83, None),
            ("reverse 1", 0x85, 3),
            ("reverse-drive 1", 0x85, 3),
            ("stall 1", 0x85, 5),
            ("missing 1", 0x81, 3),
    ):
        with plant(commissioned) as (port, control):
            control(action)
            if action.startswith(("missing", "position")):
                control("reset")
            original_command(port, result, rejections=reason)
            if result == 0x83:
                assert control("status")[-2:] == (0, 1)
            print("Original probe:", action, "accepted reference" if result == 0x83 else
                  ("fault or rejection", reason))


def legacy_client(current, path):
    spec = importlib.util.spec_from_file_location("original_packet_sender", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    with plant(current) as (port, control):
        sender = module.PacketSender(port=port, timeout=2.5)
        output = io.StringIO()
        try:
            with redirect_stdout(output):
                assert sender.connect()
                module.send_command(sender, module.CMD_HOME, 1)
        finally:
            sender.close()
        assert "ACK received." in output.getvalue() and "Fault code: 0x26" in output.getvalue(), output.getvalue()
        assert control("status")[-2:] == (5, 0)
        print("Original Python sender reached Protocol 2 but HOME expired without a keepalive")


def telemetry_contract(binary):
    with plant(binary) as (port, control):
        with serial.Serial(port, 115200, timeout=.02) as uart:
            session = Session(uart)
            control("sensor 1")
            session.command("telemetry-on")
            telemetry = []
            deadline = time.monotonic() + 2
            while len(telemetry) < 6 and time.monotonic() < deadline:
                telemetry.extend(f for f in session.poll() if 0x86 <= f[0] <= 0x88)
            assert len(telemetry) >= 6
            for start in (0, 3):
                triplet = telemetry[start:start + 3]
                assert [frame[0] for frame in triplet] == [0x86, 0x87, 0x88]
                assert len({frame[1] for frame in triplet}) == 1
            assert (telemetry[0][1] + 1) % 256 == telemetry[3][1]
            assert telemetry[0][2] == -1 and not telemetry[0][3] & 0x80
            session.command("telemetry-off")
            deadline = time.monotonic() + .35
            after_disable = []
            while time.monotonic() < deadline:
                after_disable.extend(f for f in session.poll() if 0x86 <= f[0] <= 0x88)
            assert not after_disable, after_disable


def main():
    tracking, survey, jog, default, *original = sys.argv[1:]
    with tempfile.TemporaryDirectory() as directory:
        events = Path(directory) / "events.log"
        run_tracking(tracking, events)
        if target := os.environ.get("LIFTER_TRANSCRIPT"):
            Path(target).write_text(events.read_text(), encoding="utf-8")
    run_other_profiles(survey, jog, default)
    early_reconnect(tracking)
    telemetry_contract(tracking)
    if original:
        baseline(*original[:2])
        if len(original) == 3:
            legacy_client(tracking, original[2])
    print("PTY integration passed")


if __name__ == "__main__":
    main()
