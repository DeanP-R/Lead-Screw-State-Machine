"""Terminal view for environments where a loopback browser cannot be used."""
import json
from pathlib import Path
import threading
import time

from lifter_diagnostics import fault_name, state_name


def terminal(runner, scenarios, interventions):
    keys = list(scenarios)
    speed, pause = 1.0, True
    ending = threading.Event()

    def display():
        cursor = 0
        count = -1
        generation = -1
        while not ending.wait(.2):
            data = runner.data(cursor)
            if data["generation"] != generation:
                cursor = 0
                count = -1
                generation = data["generation"]
                data = runner.data(cursor)
            cursor = data["cursor"]
            for event in data["events"]:
                if event["kind"] != "log":
                    continue
                stamp = event["virtual_ms"]
                print(f"[{stamp if stamp is not None else '—'} virtual ms] {event['message']}", flush=True)
            sample = data["snapshot"]
            if sample and data["status"] == "Running" and sample["clock"] != count:
                count = sample["clock"]
                print(f"{sample['elapsed']:.0f} ms · {state_name(int(sample['state']))} · "
                      f"position {sample['position']:.1f} · encoder {sample['encoder']:.0f} · "
                      f"velocity {sample.get('encoder_velocity', 0):+.3f} counts/ms · "
                      f"ToF {sample['tof']:.0f} mm {'valid' if sample['valid'] else 'invalid'} · "
                      f"PWM {sample['pwm']:.0f} dir {sample['direction']:+.0f} · "
                      f"target {sample['target']:.0f} / standoff {sample['standoff']:.0f} mm · "
                      f"home {'valid' if sample['homed'] else 'invalid'} · "
                      f"{fault_name(int(sample['fault']))}", flush=True)
                time.sleep(.35)

    def menu():
        for index, key in enumerate(keys, 1):
            print(f"{index:2}  {scenarios[key][0]}")
        print("Type a number to select, all, verify, speed 0.25, pause on/off, export [path], or quit.")
        print("During a run use Enter to continue a stage, cancel, or inject ACTION.")

    output = threading.Thread(target=display, daemon=True)
    output.start()
    menu()
    try:
        while True:
            text = input("> ").strip()
            try:
                if not text:
                    runner.paused = False
                elif text == "quit":
                    return
                elif text == "menu":
                    menu()
                elif text == "cancel":
                    runner.abort = True
                elif text.startswith("speed "):
                    speed = float(text.split()[1])
                    if not .1 <= speed <= 3:
                        speed = 1.0
                        raise ValueError("Playback speed must be within 0.1–3×")
                    runner.speed, runner.speed_dirty = speed, True
                elif text in ("pause off", "pause on"):
                    pause = text.endswith("on")
                elif text == "inject":
                    print(", ".join((*interventions, "disconnect", "reconnect", "home",
                                     "confirm", "away", "near", "track", "stop", "clear", "finish")))
                elif text.startswith("inject "):
                    action = text[7:]
                    if action not in (*interventions, "disconnect", "reconnect", "home", "confirm",
                                      "away", "near", "track", "stop", "clear", "finish"):
                        raise ValueError("Unknown action. Type inject to list actions.")
                    with runner.lock:
                        runner.actions_queue.append(action)
                elif text == "export" or text.startswith("export "):
                    path = Path(text[7:] or "lifter-demo-results.json")
                    with path.open("x", encoding="utf-8") as stream:
                        json.dump(runner.data(), stream, indent=2)
                    print(f"Exported {path}")
                else:
                    key = keys[int(text) - 1] if text.isdecimal() and 1 <= int(text) <= len(keys) else text
                    if key not in (*scenarios, "all", "verify"):
                        raise ValueError("Choose a scenario, or type menu")
                    if key in scenarios:
                        print(scenarios[key][1])
                    runner.start(key, speed, pause)
            except (ValueError, OSError) as error:
                print(error)
    except (EOFError, KeyboardInterrupt):
        pass
    finally:
        ending.set()
        runner.abort = True
        if runner.thread:
            runner.thread.join(timeout=5)
