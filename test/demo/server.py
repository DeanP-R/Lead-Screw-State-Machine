#!/usr/bin/env python3
"""Loopback-only engineering demonstration. No physical serial ports are opened."""
import argparse
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
import signal
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
import time
from urllib.parse import urlparse

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / "test"))
sys.path.insert(0, str(ROOT / "val"))
from lifter_diagnostics import FAULTS, STATES, Rejected
from scenarios import SCENARIOS, connected, run_case

ORDER = list(SCENARIOS)[:20]
SOURCES = {
    "native": ("test/test_native/test_protocol_control.cpp",),
    "protocol": ("test/test_protocol_compatibility.py", "test/test_diagnostics.py"),
    "scenarios": ("test/simulation/scenarios.cpp",),
    "endurance": ("test/simulation/plant.cpp",),
    "demo": ("test/demo/scenarios.py",),
    "comparison": ("test/demo/compare.sh",),
}
NOTES = {
    "native": "Unity exercises codec, pure gates and selected state-machine behaviour with mocks. Inspect TEST_ASSERT expressions and their expected numeric values.",
    "protocol": "Python checks wire layout, signed values, CRC, telemetry sequence and host parsing/decoding. The full suite separately runs actual Python clients over the virtual PTY.",
    "scenarios": "Named fault checks inject explicit time, motion and communication conditions. fuzz() uses 20 fixed xorshift seeds × 2,000 events × 2 profiles. It mixes commands, arbitrary bytes, motion, failed range/Wire, resets and clock advances. Its assertions target permitted PWM states, fresh tracking data, home validity in Fault and reset output. A failing invariant prints the seed and recent event history; untested event combinations remain possible.",
    "endurance": "Experiment::run reuses actual controller logic with a virtual plant. The fixed xorshift stream chooses positioning targets. Every seventh cycle loses range. The test checks home, movement tolerance, tracking deadband, ordering, recovery, and CRC saturation. A failure prints seed, cycle, clock, fault and the last 32 operations.",
    "demo": "These assertions drive the interactive PTY demonstration. They add observable stage checks while reusing the same plant and Python Session as the automated integration suite.",
    "comparison": "Original probes come from commit 3143fa7 and compile the archived 4621f8c firmware. The two mutations edit only disposable copies. Each mutation must fail the expected named assertion.",
}
MANUAL = {
    "encoder failure": "encoder 1", "encoder restored": "encoder 0",
    "sensor failure": "sensor 1", "sensor restored": "sensor 0",
    "I²C timeout": "bus 1", "I²C restored": "bus 0",
    "obstruction": "obstruction -500", "remove obstruction": "obstruction 1",
    "reverse encoder": "reverse 1", "restore encoder direction": "reverse 0",
    "reverse motor": "reverse-drive 1", "restore motor direction": "reverse-drive 0",
    "motor stall": "stall 1", "release motor": "stall 0",
    "pause foreground": "pause 200", "move surface": "surface 24",
}


class Cancelled(Exception):
    pass


class Runner:
    def __init__(self, directory):
        self.directory = Path(directory)
        self.lock = threading.RLock()
        self.thread = None
        self.abort = False
        self.paused = False
        self.stage_pauses = True
        self.speed = 1.0
        self.speed_dirty = False
        self.actions_queue = deque()
        self.snapshot = {}
        self.events = []
        self.samples = []
        self.results = []
        self.scenario = ""
        self.progress = ""
        self.status = "Ready"
        self.last_command = ""
        self.last_response = ""
        self.started = time.monotonic()
        self.generation = 0

    def event(self, kind, message):
        with self.lock:
            self.events.append({"kind": kind, "message": str(message),
                                "wall_s": round(time.monotonic() - self.started, 3),
                                "virtual_ms": self.snapshot.get("elapsed"),
                                "scenario": self.scenario})
            if kind == "command":
                self.last_command = message
            elif kind == "response":
                self.last_response = message

    def log(self, message):
        self.event("log", message)

    def sample(self, snapshot):
        with self.lock:
            self.snapshot = snapshot.copy()
            self.samples.append({**snapshot, "scenario": self.scenario})

    def check(self):
        if self.abort:
            raise Cancelled()

    def actions(self, bench):
        with self.lock:
            pending = list(self.actions_queue)
            self.actions_queue.clear()
            speed_dirty = self.speed_dirty
            self.speed_dirty = False
        if speed_dirty and not self.paused:
            bench.control(f"playback {self.speed}")
        for action in pending:
            if action == "finish" and self.scenario == "manual":
                bench.command("stop")
                bench.finished = True
                continue
            if action in MANUAL:
                self.log("Manual injection · " + action)
                bench.control(MANUAL[action])
            elif action == "disconnect":
                bench.control("mark")
                bench.session.keepalive = False
                self.log("Manual injection · host stopped keepalives")
            elif action == "reconnect":
                bench.session.keepalive = True
                bench.session.handshake()
            elif not bench.original:
                try:
                    if action == "home":
                        bench.home_id = None
                        bench.command("home")
                    elif action == "confirm":
                        if bench.home_id is None or bench.sample()["state"] != 6:
                            self.log("No pending HOME candidate")
                        else:
                            bench.command("confirm", bench.home_id)
                    elif action == "away":
                        bench.command("absolute", -1000)
                    elif action == "near":
                        bench.command("absolute", -25)
                    else:
                        bench.command(action)
                except (Rejected, TimeoutError, AssertionError) as error:
                    self.log(str(error))

    def stage(self, title, bench=None):
        self.check()
        self.progress = title
        self.log("Stage · " + title)
        if not self.stage_pauses:
            return
        if bench:
            bench.control("playback 0")
            bench.sample()
        self.paused = True
        self.status = "Paused at stage"
        self.log("Select Continue to advance. The plant clock is frozen at live stage stops.")
        while self.paused:
            self.check()
            time.sleep(.06)
        self.check()
        if bench:
            bench.control(f"playback {self.speed}")
        self.status = "Running"

    def stream(self, args, expect=0, env=None):
        self.log("$ " + " ".join(map(str, args)))
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "output.log"
            with path.open("w") as output, path.open() as reader:
                proc = subprocess.Popen(args, cwd=ROOT, stdout=output, stderr=subprocess.STDOUT,
                                        env=env, start_new_session=True)
                try:
                    while True:
                        end = proc.poll()
                        for line in reader.read().splitlines():
                            self.log(line)
                        if end is not None:
                            if end != expect:
                                raise AssertionError(f"process exit {end}, expected {expect}")
                            return
                        self.check()
                        time.sleep(.12)
                finally:
                    if proc.poll() is None:
                        os.killpg(proc.pid, signal.SIGTERM)
                        try:
                            proc.wait(timeout=3)
                        except subprocess.TimeoutExpired:
                            os.killpg(proc.pid, signal.SIGKILL)
                            proc.wait()

    def binary(self, profile, revision="2c4fb18"):
        self.check()
        target = self.directory / f"{revision}-{profile}"
        if not target.exists():
            if revision == "4621f8c":
                args = ["bash", "test/build-virtual-lifter.sh", str(target), "original-" + profile]
            else:
                args = ["bash", "test/build-virtual-lifter.sh", str(target), profile, revision]
            self.stream(args)
        return target

    def endurance(self):
        binary = self.binary("tracking")
        self.stage("Run existing 3,000-cycle deterministic experiment (accelerated)")
        self.stream([str(binary), "--cycles", "3000", "--progress"])
        self.log("PASS · production experiment exited zero after checking its own assertions")

    def tests(self):
        self.stage("Run Python protocol and diagnostic tests")
        self.stream([sys.executable, "-B", "-m", "unittest", "discover", "-s", "test", "-p", "test_*.py", "-v"])
        self.stage("Run named fault scenarios including seeded fuzz on both profiles")
        self.stream(["bash", "test/run-simulation.sh"])

    def verify(self):
        self.stage("Run unmodified automated verification entry point")
        self.stream(["bash", "test/verify.sh"])

    def compare(self):
        self.stage("Repeat the same obstruction coordinate on all three revision builds")
        for revision in ("4621f8c", "11d02ea", "2c4fb18"):
            with connected(self, revision=revision) as bench:
                bench.control("obstruction -500")
                if bench.original:
                    reply = bench.raw(1, 30)
                    bench.expect(reply[0] == 0x80, "original protocol ACKed HOME")
                    state = bench.wait(lambda d: d["state"] in (0, 5), "original home completion")
                    bench.expect(state["homed"] and state["position"] < -700,
                                 "reproduced original defect: wrong physical reference was accepted")
                else:
                    bench.command("home")
                    state = bench.wait(lambda d: d["state"] == 6, "candidate")
                    bench.expect(not state["homed"] and state["position"] < -700 and not state["pwm"],
                                 "wrong physical reference is an unverified candidate with drive off")
                    bench.command("stop")
        self.stage("Read accepted START_TRACKING sequence on the intermediate and current builds")
        for revision in ("11d02ea", "2c4fb18"):
            with connected(self, revision=revision) as bench:
                sequence = bench.prepare_tracking()
                previous, known = bench.session.query(18)
                self.log(f"{revision}: accepted START_TRACKING sequence {sequence}, page 18 returned {previous}")
                bench.expect(known and ((previous != sequence) if bench.intermediate else previous == sequence),
                             "reproduced missing sequence commit" if bench.intermediate
                             else "accepted tracking sequence was committed")
                bench.command("stop")
        self.stage("Execute archived regressions and the two isolated negative controls")
        self.log("Expected corrections: configure the Wire deadline, withhold a home reference after a stationary seek, "
                 "fault on reverse motion, reject a second survey, and stop a correction when ToF becomes invalid.")
        self.log("The historical Wire probe checks configuration. It does not emulate an electrical bus lock.")
        self.stream(["bash", "test/demo/compare.sh"])

    def run(self, selection):
        keys = ORDER if selection == "all" else [selection]
        try:
            for index, key in enumerate(keys, 1):
                self.check()
                self.scenario = key
                self.snapshot = {}
                self.last_command = self.last_response = ""
                title = SCENARIOS.get(key, ("Complete automated verification",))[0]
                self.log(f"{index}/{len(keys)} · {title}")
                if key in SCENARIOS:
                    self.log(SCENARIOS[key][1])
                start = time.monotonic()
                try:
                    self.verify() if key == "verify" else run_case(self, key)
                except Cancelled:
                    raise
                except Exception as error:
                    self.log(f"FAIL · {error}")
                    self.results.append({"scenario": key, "result": "failed", "reason": str(error)})
                else:
                    self.results.append({"scenario": key, "result": "passed",
                                         "wall_s": round(time.monotonic() - start, 2)})
                    self.log("Result · PASS")
            self.status = "Finished with failures" if any(r["result"] == "failed" for r in self.results) else "Finished"
        except Cancelled:
            self.status = "Stopped"
            self.log("Run stopped; virtual process closed")
        finally:
            self.paused = False

    def start(self, selection, speed, pause):
        with self.lock:
            if self.thread and self.thread.is_alive():
                raise ValueError("Stop the active run before starting another")
            self.abort = self.paused = False
            self.speed, self.stage_pauses = speed, pause
            self.actions_queue.clear()
            self.events, self.samples, self.results = [], [], []
            self.generation += 1
            self.started = time.monotonic()
            self.status = "Running"
            self.thread = threading.Thread(target=self.run, args=(selection,), daemon=True)
            self.thread.start()

    def data(self, cursor=None):
        with self.lock:
            payload = {"status": self.status, "progress": self.progress, "paused": self.paused,
                       "scenario": self.scenario, "snapshot": self.snapshot, "events": self.events[cursor:],
                       "results": list(self.results), "cursor": len(self.events), "generation": self.generation,
                       "command": self.last_command,
                       "response": self.last_response}
            if cursor is None:
                payload["samples"] = list(self.samples)
                payload["units"] = {"elapsed": "virtual ms", "position": "virtual encoder counts",
                                    "velocity": "counts/virtual ms"}
            return payload


def make_handler(runner):
    class Handler(BaseHTTPRequestHandler):
        def reply(self, data, content_type="application/json", status=200):
            raw = data if isinstance(data, bytes) else json.dumps(data).encode()
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)

        def local_host(self):
            port = self.server.server_port
            return self.headers.get("Host") in (f"localhost:{port}", f"127.0.0.1:{port}")

        def do_GET(self):
            if not self.local_host():
                return self.reply({"error": "Use the printed loopback URL"}, status=403)
            path = urlparse(self.path)
            if path.path == "/":
                return self.reply((HERE / "index.html").read_bytes(), "text/html; charset=utf-8")
            if path.path == "/menu":
                return self.reply({"scenarios": SCENARIOS, "manual": list(MANUAL), "notes": NOTES,
                                   "faults": FAULTS, "states": STATES})
            if path.path == "/export":
                return self.reply(runner.data())
            if path.path.startswith("/state/"):
                try:
                    return self.reply(runner.data(int(path.path.split("/")[-1])))
                except ValueError:
                    return self.reply({"error": "Invalid event cursor"}, status=400)
            if path.path.startswith("/source/"):
                tag = path.path.split("/")[-1]
                if tag in ("changes", "sequence-change"):
                    base = "4621f8c" if tag == "changes" else "11d02ea"
                    text = subprocess.check_output(["git", "diff", base, "2c4fb18", "--",
                                                    "src/state_machine.cpp", "src/distance_sensor.cpp",
                                                    "src/homing.cpp", "src/command_handler.cpp",
                                                    "src/motor_driver.cpp"], cwd=ROOT, text=True)
                    return self.reply({"text": text})
                if tag in SOURCES:
                    chunks = []
                    for source in SOURCES[tag]:
                        lines = (ROOT / source).read_text().splitlines()
                        chunks.append(source + "\n" + "\n".join(f"{i:4}  {line}" for i, line in enumerate(lines, 1)))
                    return self.reply({"text": "\n\n".join(chunks)})
            return self.reply({"error": "Unknown route"}, status=404)

        def do_POST(self):
            # The local API accepts only same-origin browser writes or an explicit CLI client.
            origin = self.headers.get("Origin")
            if not self.local_host() or (origin and origin != "http://" + self.headers.get("Host", "")):
                return self.reply({"error": "Origin rejected"}, status=403)
            try:
                size = int(self.headers.get("Content-Length", "0"))
                if not 0 < size < 4096:
                    raise ValueError("Invalid request size")
                data = json.loads(self.rfile.read(size))
                if not isinstance(data, dict):
                    raise ValueError("Request must be a JSON object")
                action = data.get("action")
                if action == "run":
                    selection = data["scenario"]
                    if selection not in (*SCENARIOS, "all", "verify"):
                        raise ValueError("Unknown scenario")
                    speed = float(data.get("speed", 1))
                    if not .1 <= speed <= 3:
                        raise ValueError("Playback range is 0.1–3×")
                    runner.start(selection, speed, bool(data.get("pause")))
                elif action == "continue":
                    runner.paused = False
                elif action == "cancel":
                    runner.abort = True
                elif action == "speed":
                    speed = float(data["value"])
                    if not .1 <= speed <= 3:
                        raise ValueError("Playback range is 0.1–3×")
                    runner.speed, runner.speed_dirty = speed, True
                elif action == "manual":
                    value = data["value"]
                    if value not in (*MANUAL, "home", "confirm", "away", "near", "track",
                                     "stop", "clear", "disconnect", "reconnect", "finish"):
                        raise ValueError("Unknown bench action")
                    with runner.lock:
                        runner.actions_queue.append(value)
                else:
                    raise ValueError("Unknown action")
                return self.reply({"ok": True})
            except (KeyError, TypeError, ValueError) as error:
                return self.reply({"error": str(error)}, status=400)

        def log_message(self, *_):
            pass

    return Handler


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--terminal", action="store_true", help="Use the interactive text interface")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix="lifter-demo-") as directory:
        runner = Runner(directory)
        if args.terminal:
            from terminal import terminal
            terminal(runner, SCENARIOS, MANUAL)
            return
        try:
            server = ThreadingHTTPServer(("127.0.0.1", args.port), make_handler(runner))
        except PermissionError:
            if not sys.stdin.isatty():
                parser.exit(1, "Loopback sockets are unavailable. Launch with --terminal.\n")
            print("Loopback sockets are unavailable. Opening the terminal interface.", flush=True)
            from terminal import terminal
            terminal(runner, SCENARIOS, MANUAL)
            return
        with server:
            print(f"Open http://127.0.0.1:{server.server_port}/ in a browser", flush=True)
            try:
                server.serve_forever()
            except KeyboardInterrupt:
                runner.abort = True
                if runner.thread:
                    runner.thread.join(timeout=5)


if __name__ == "__main__":
    main()
