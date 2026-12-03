"""Real PTY scenarios with explicit, observable assertions."""
from contextlib import contextmanager
import time

import serial

from virtual_integration import Process
from lifter_diagnostics import Parser, Rejected, Session, encode, describe

SCENARIOS = {
    "startup": ("Normal startup and initialisation", "Boot the default profile and negotiate Protocol 2. The Nano logic should stay Idle with the bridge off, and reject HOME while the commissioning gate is closed."),
    "home": ("Successful homing and confirmation", "Seek the virtual upper stop and back off. Inspect the unverified candidate against the plant reference. Confirm only then, and check that Idle has a valid home."),
    "position": ("Normal positioning", "Home, move in both directions, then check the settled encoder against the target within five counts and require PWM off."),
    "tracking": ("Distance tracking", "Move the virtual surface to create ToF error. Require tracking to settle within the two-millimetre deadband and remain homed."),
    "stall": ("Motor stall", "Freeze the plant during a position move. The encoder stops changing and the progress watchdog should fault and disable PWM."),
    "encoder": ("Encoder failure", "Freeze only encoder feedback while the physical plant can still move. Require a move-stall fault and disabled PWM."),
    "reverse": ("Reversed encoder direction", "Invert the encoder feedback before HOME. The observed counts should go the wrong way and homing should fault."),
    "obstruction": ("Mechanical obstruction during homing", "Insert an obstruction at −500 virtual counts. Current firmware should stop at a candidate without claiming home. Inspect the wrong physical location and discard the candidate."),
    "tof": ("Invalid ToF measurement during tracking", "Invalidate the sensor during an active correction. The correction should stop and prolonged loss should latch the sensor fault."),
    "wire": ("I²C transaction timeout", "Return timeout from the simulated Wire transaction during active tracking. Observe the timeout flag, motor inhibition, and sensor fault."),
    "foreground": ("Foreground control-loop stall", "Skip the foreground loop for 200 virtual milliseconds while Timer 2 continues ticking. Expect PWM to stop after 150 ticks and the cutoff fault to latch when loop service resumes."),
    "link": ("Communication loss during movement", "Stop sending keepalives during a long move. Compare the 1,500 ms firmware lease with the observed stop and fault."),
    "stop": ("STOP during movement", "Mark an active move, then send a real framed STOP over the PTY. Require Idle and disabled PWM."),
    "busy": ("Conflicting movement commands", "Send a new target during an active move. Require Busy and verify that the original target is still active. Then keep slow forward progress to show the absolute movement deadline."),
    "crc": ("Corrupted serial packets", "Flip one bit in a HOME frame’s CRC. Require Bad CRC, incremented CRC counter, and no motor output."),
    "sequence": ("Command sequence errors", "Replay the sequence from an accepted move. Require a sequence rejection and show that the replay never replaces the target."),
    "recover": ("Fault recovery", "Cause a move stall, restore the plant and clear the fault. Check that clearing retains no home or pending motion, then perform a new reference."),
    "rollover": ("Clock rollover", "Start the virtual clock near the 32-bit boundary, reboot the controller, then home across the wrap. A successful reference checks elapsed-time scheduling around the wrap."),
    "endurance": ("Endurance testing", "Run the existing deterministic endurance experiment. It exercises both move directions, repeated homing and tracking, intermittent loss and recovery, sequence wrap, and CRC saturation. Output and exit status determine the result."),
    "compare": ("Original versus current firmware", "Build archived firmware via Git. Compare the same obstruction and active-tracking injection, check the intermediate tracking sequence, and run the five historical regressions and two isolated mutations."),
}
SCENARIOS["manual"] = ("Manual bench", "Start a real virtual lifter with the Protocol 2 client. Use the bench controls to command it and inject faults. Finish or cancel the session when done.")
SCENARIOS["tests"] = ("Walk through automated tests", "Open the source assertions in the Evidence tab, then run existing Python tests, named fault checks and seeded fuzz tests. The separate full verification entry includes Unity and the Nano build.")


class Bench:
    def __init__(self, run, child, serial_port, original=False, intermediate=False):
        self.run, self.child, self.port = run, child, serial_port
        self.original = original
        self.intermediate = intermediate
        self.session = Session(serial_port, run.log, keepalive=not original)
        self.home_id = None
        self.latest = {}
        self.first_clock = None
        self.previous_clock = None
        self.wraps = 0
        self.next_sample = 0
        self.trace = Parser()
        self.finished = False

    def control(self, text):
        self.child.send(text)
        return self.child.expect(r"^plant ", timeout=3)

    def sample(self):
        self.child.send("inspect")
        fields = self.child.expect(r"^inspect ", timeout=3).split()[1:]
        names = ("clock position velocity encoder pwm direction tof valid tof_timeout state homed fault "
                 "obstruction target origin encoder_sign standoff operation_elapsed disable_ms disable_displacement disable_physical "
                 "transitions unexpected_transitions unintended_enables lower upper wire_us seek_ms move_ms sensor_ms progress_ms backoff_ms lease_ms cutoff_ms").split()
        previous = self.latest
        self.latest = dict(zip(names, map(float, fields)))
        if previous:
            span = (int(self.latest["clock"]) - int(previous["clock"])) & 0xFFFFFFFF
            self.latest["encoder_velocity"] = (self.latest["encoder"] - previous["encoder"]) / span if span else 0
        clock = int(self.latest["clock"])
        if self.first_clock is None:
            self.first_clock = clock
        if self.previous_clock is not None and clock < self.previous_clock:
            self.wraps += 1
        self.previous_clock = clock
        self.latest["elapsed"] = (clock - self.first_clock) & 0xFFFFFFFF
        self.latest["wraps"] = self.wraps
        self.latest["revision"] = "4621f8c" if self.original else "11d02ea" if self.intermediate else "2c4fb18"
        self.run.sample(self.latest)
        return self.latest

    def pump(self):
        self.run.check()
        self.run.actions(self)
        if not self.original:
            for frame in self.session.poll():
                if frame[0] == 0x89:
                    self.home_id = frame[1]
            # A completion consumed in exchange also lives in Session.events.
            for frame in self.session.events:
                if frame[0] == 0x89:
                    self.home_id = frame[1]
        now = time.monotonic()
        if now >= self.next_sample:
            self.sample()
            self.next_sample = now + 0.10

    def wait(self, condition, description, max_ms=10000):
        start = int(self.sample()["clock"])
        if condition(self.latest):
            return self.latest
        deadline = time.monotonic() + max_ms / max(0.1, self.run.speed) / 1000 + 10
        while True:
            self.pump()
            if condition(self.latest):
                return self.latest
            elapsed = (int(self.latest["clock"]) - start) & 0xFFFFFFFF
            if elapsed > max_ms or time.monotonic() > deadline:
                raise AssertionError(f"{description} did not occur within {max_ms} simulated ms")
            time.sleep(0.015)

    def ticks(self, duration):
        start = int(self.sample()["clock"])
        return self.wait(lambda s: ((int(s["clock"]) - start) & 0xFFFFFFFF) >= duration,
                         f"{duration} virtual ms", duration + 1200)

    def expect(self, condition, assertion):
        if not condition:
            self.run.log("FAIL · " + assertion)
            raise AssertionError(assertion)
        self.run.log("PASS · " + assertion)

    def command(self, name, value=0):
        self.run.check()
        self.run.event("command", f"{name} {value}")
        try:
            sequence = self.session.command(name, value)
        except Rejected as error:
            self.run.event("response", str(error))
            raise
        self.run.event("response", f"Accepted {name} [{sequence}]")
        return sequence

    def stage(self, name):
        self.run.stage(name, self)

    def home(self, staged=False):
        if staged:
            self.stage("Seek and back off")
        seq = self.command("home")
        self.wait(lambda d: d["state"] in (5, 6), "HOME candidate or fault")
        s = self.sample()
        self.expect(s["state"] == 6 and not s["pwm"] and not s["homed"],
                    "candidate is state 6, PWM is zero, home is invalid")
        self.expect(abs(s["position"] + 320) <= 15,
                    "plant backoff is within 15 counts of the nominal −320 reference")
        if staged:
            self.stage(f"Inspect virtual reference, then confirm sequence {seq}")
        self.command("confirm", seq)
        s = self.sample()
        self.expect(s["state"] == 0 and s["homed"] and abs(s["encoder"]) <= 1,
                    "confirmation enters Idle with valid home and encoder zero")

    def move(self, target):
        self.command("absolute", target)
        self.wait(lambda s: s["state"] in (0, 5), "position move to finish")
        s = self.ticks(60)
        self.expect(s["state"] == 0 and not s["pwm"] and abs(s["encoder"] - target) <= 5,
                    f"settled at {target} ±5 counts with output off (actual {s['encoder']:.0f})")

    def prepare_tracking(self):
        self.home()
        self.move(-25)
        self.control("surface 24")
        self.wait(lambda s: s["valid"] and s["tof"] > 17, "valid off-target distance")
        self.ticks(350)
        sequence = self.command("track")
        self.next_sample = 0
        self.wait(lambda s: s["state"] == 3 and s["pwm"] > 0, "powered tracking correction")
        return sequence

    def fault(self, expected, max_ms=6000):
        s = self.wait(lambda d: d["state"] == 5, "latched fault", max_ms)
        self.expect(s["fault"] == expected and not s["pwm"] and not s["homed"],
                    f"expected fault {expected:#04x}, actual {int(s['fault']):#04x}; PWM off and home invalid")
        if s["disable_ms"] >= 0:
            self.run.log(f"Measured from mark to PWM off: {s['disable_ms']:.0f} virtual ms; "
                         f"encoder change {s['disable_displacement']:+.0f} counts, "
                         f"plant change {s['disable_physical']:+.1f} counts")
        if not self.original:
            self.session.diagnostics(range(8, 15))

    def raw(self, command, seq, crc_error=False):
        sent = f"Raw frame {command:#04x}, sequence {seq}" + (" with flipped CRC bit" if crc_error else "")
        self.run.event("command", sent)
        self.run.log(sent)
        frame = bytearray(encode(command, seq))
        if crc_error:
            frame[8] ^= 1
        self.port.write(frame)
        deadline = time.monotonic() + 3
        while time.monotonic() < deadline:
            for packet in self.trace.feed(self.port.read(64)):
                if packet[1] == seq:
                    self.run.log(describe(*packet) or f"Frame {packet!r}")
                    self.run.event("response", describe(*packet) or str(packet))
                    return packet
        raise AssertionError("Raw command did not produce a correlated response")


@contextmanager
def connected(run, profile="tracking", revision="2c4fb18"):
    binary = run.binary(profile, revision)
    child = Process([str(binary), str(run.speed)])
    try:
        port = child.expect(r"^/dev/pts/", 5)
        run.log(f"Virtual UART {port} · {revision} · {profile}")
        with serial.Serial(port, 115200, timeout=.012, write_timeout=.25, exclusive=True) as uart:
            b = Bench(run, child, uart, revision == "4621f8c", revision == "11d02ea")
            b.sample()
            if not b.original:
                b.session.handshake()
            yield b
    finally:
        child.close()


def run_case(run, case):
    if case in ("endurance", "compare", "tests"):
        return getattr(run, case)()
    with connected(run, "default" if case == "startup" else "tracking") as b:
        b.stage(SCENARIOS[case][0])
        if case == "startup":
            b.control("surface 60")
            s = b.wait(lambda d: d["valid"], "valid startup range")
            b.expect(s["wire_us"] == 3000 and not s["tof_timeout"], "Wire timeout is configured and ToF reports valid")
            b.expect(s["state"] == 0 and not s["pwm"] and not s["homed"], "default build Idle, bridge off, unhomed")
            try:
                b.command("home")
            except Rejected as error:
                b.expect("Commissioning gate closed" in str(error), "HOME returns commissioning-gate rejection")
            else:
                raise AssertionError("Default build admitted motion")
        elif case == "manual":
            run.log("Use the Bench buttons. Home confirmation is explicitly yours.")
            while not b.finished:
                b.pump()
                time.sleep(.02)
            s = b.sample()
            b.expect(not s["pwm"], "bench ended with STOP and PWM disabled")
        elif case == "home":
            b.home(staged=True)
        elif case == "position":
            b.home()
            b.stage("Move away from home, then return toward it")
            b.move(-180)
            b.move(-30)
        elif case in ("tracking", "tof", "wire"):
            b.prepare_tracking()
            if case == "tracking":
                s = b.wait(lambda s: s["state"] == 3 and not s["pwm"] and s["valid"] and
                           abs(s["tof"] - s["standoff"]) <= 2, "tracking within deadband")
                b.expect(s["homed"], "tracking entered the deadband and retained home")
                b.command("stop")
            else:
                b.stage("Inject the invalid measurement" if case == "tof" else "Inject the I²C transaction timeout")
                b.control("sensor 1" if case == "tof" else "bus 1")
                b.wait(lambda s: not s["valid"] and not s["pwm"] and
                       (case != "wire" or s["tof_timeout"]), "invalid sample inhibits tracking", 1500)
                b.fault(0x30)
        elif case == "reverse":
            b.control("reverse 1")
            b.command("home")
            b.fault(3)
        elif case == "obstruction":
            b.control("obstruction -500")
            b.command("home")
            s = b.wait(lambda d: d["state"] == 6, "unverified candidate")
            b.expect(not s["homed"] and not s["pwm"] and s["position"] < -700,
                     "obstruction only produces a disabled unverified candidate at the wrong location")
            b.stage("Discard the invalid physical reference")
            b.command("stop")
        elif case == "crc":
            before = b.session.query(15)[0]
            reply = b.raw(1, 201, True)
            b.expect(reply[0] == 0x81 and reply[3] == 1, "NACK Bad CRC")
            b.expect(b.session.query(15)[0] == before + 1 and not b.sample()["pwm"],
                     "CRC count increased by one; PWM remained disabled")
        elif case == "rollover":
            b.control("clock 4294966800")
            b.control("reset")
            b.first_clock = b.previous_clock = None
            b.home()
            b.expect(b.wraps >= 1, "home completed across the observed 32-bit clock wrap")
        else:
            b.home()
            b.stage("Begin a long positioning move")
            seq = b.command("absolute", -1300)
            b.wait(lambda s: s["pwm"] > 0, "motor running")
            b.stage("Observe the active target before intervening")
            if case in ("stall", "encoder", "recover", "foreground"):
                b.control({"stall": "stall 1", "encoder": "encoder 1", "recover": "stall 1",
                           "foreground": "pause 200"}[case])
                b.fault(0x25 if case == "foreground" else 0x20)
                if case == "recover":
                    b.stage("Remove the stall and clear the fault")
                    b.control("stall 0")
                    b.command("clear")
                    s = b.sample()
                    b.expect(s["state"] == 0 and not s["pwm"] and not s["homed"], "clear returns Idle without motion or home")
                    b.home()
            elif case == "link":
                b.control("mark")
                b.session.keepalive = False
                b.fault(0x26)
            elif case == "stop":
                b.control("mark")
                b.command("stop")
                s = b.sample()
                b.expect(s["state"] == 0 and not s["pwm"], "STOP returns Idle and disables PWM")
                run.log(f"STOP mark → PWM off: {s['disable_ms']:.0f} virtual ms")
            elif case in ("busy", "sequence"):
                if case == "sequence":
                    reply = b.raw(2, seq)
                    b.expect(reply[0] == 0x81 and reply[3] == 9, "sequence replay receives NACK 9")
                else:
                    start = int(b.sample()["clock"])
                    try:
                        b.command("absolute", -900)
                    except Rejected as error:
                        b.expect("Busy" in str(error), "conflicting move receives Busy")
                        run.log(f"Before transaction → handled rejection: "
                                f"{(int(b.sample()['clock']) - start) & 0xFFFFFFFF} virtual ms (includes host polling)")
                    else:
                        raise AssertionError("Conflicting command accepted")
                b.expect(b.sample()["target"] == -1300, "original target stayed active")
                if case == "busy":
                    b.stage("Keep encoder progress while testing the original move deadline")
                    b.control("pace 0.12")
                    b.fault(0x21, 9500)
                    elapsed = b.session.query(12)[0]
                    limit = b.sample()["move_ms"]
                    b.expect(elapsed == limit, f"fault snapshot elapsed {elapsed} ms, configured move limit {limit:.0f} ms")
                else:
                    b.command("stop")
        last = b.sample()
        b.expect(not last["unintended_enables"], "zero ticks with PWM enabled outside motion-capable states")
        b.expect(not last["unexpected_transitions"], "zero disallowed transitions under the documented transition rules")
