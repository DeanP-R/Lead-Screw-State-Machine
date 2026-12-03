# Witness the lifter verification

From the repository root, run:

```bash
bash test/demo.sh
```

Open the printed loopback URL, normally `http://127.0.0.1:8765/`. The demo uses Python 3, pyserial, Git, Bash, the existing C++ compiler and Linux pseudo-terminals. The browser uses built-in APIs and loads no external resources. It accepts no physical serial port. Use `--port 0` to choose an available port.

The terminal view shares the same runner:

```bash
bash test/demo.sh --terminal
```

## What to try

1. Choose **Successful homing and confirmation** at 0.5× with **Pause between stages** selected. Continue through seek and backoff, then inspect state `Home candidate`, PWM off, and invalid home. The runner checks the virtual position against nominal backoff before continuing to confirmation. The clock is frozen at each stage stop.
2. Choose **Encoder failure** or **Foreground control-loop stall**. Continue to the active move, note the command and motor output, and continue into the injection. Compare the recorded virtual time and encoder and plant displacement from injection to PWM off. The timer cutoff can disable PWM while the foreground is still paused.
3. Choose **Manual bench**. Send **home**, inspect the candidate, then **confirm**. Send **away**, then inject an encoder failure, sensor failure, reversed polarity, obstruction or communication loss. Use the paired restoration action, then **clear** and re-home as needed. **Finish bench** sends STOP. Injecting a fault during a scripted scenario can deliberately make an assertion fail.
4. Choose **Original versus current firmware**. Compare the obstruction result and the tracking sequence readback. Open **Evidence and source assertions**, then choose the historical source diffs or mutation harness. Five archived regression probes fail against the original as expected, pass on the later revisions, and two of those assertions are then challenged with disposable mutants. The negative-control failures appear as actual subprocess output.
5. Choose **Walk through automated tests** to run the Python and named checks, including fuzz. In the Evidence panel, switch among native, protocol, named/fuzz, and endurance source. The assertion filter shows the relevant lines with numbers. **Run complete automated verification** calls the existing `test/verify.sh` entry point and also requires the normal PlatformIO toolchain. **Run all 20** runs the engineering demonstration menu.
6. Select **Export latest run as JSON** before starting a new run. The file contains event messages, live samples, assertion outcomes and units. Browser reload keeps the latest server-side run available. Terminal mode supports `export [path]` and `inject` to list bench actions.

## What is being measured

Browser and terminal values are read from the existing plant, firmware diagnostics, and decoded UART traffic. The frontend draws the latest physical position, obstruction, and active encoder target converted to plant coordinates. The canvas does not advance motion on its own. The physical velocity is the plant model’s state. The displayed encoder velocity is calculated from consecutive observed counts.

Time to PWM off and displacement use the virtual tick at which output falls, relative to the injection marker. At the communication marker a keepalive may already be partway through its lease. The Busy latency shown includes host query and polling time. That scenario then slows the plant while keeping encoder progress, and compares the actual fault-snapshot elapsed time with the move deadline. The transition and unintended-enable counters check the simulated tick observations against the demo’s state and PWM rules. They cannot detect sub-tick electrical behavior or establish real actuator performance. The CRC, move-duration and lease assertions are also available in their named source tests.

Live plant runs obey the playback control. Standalone unit, fuzz and endurance runs use their existing deterministic test clocks and report subprocess output at native speed. Their printed seed and history are only relevant to the simulated inputs and assertions used there.

The live build uses the source at `2c4fb18`. Comparison archives `4621f8c`, `11d02ea` and `2c4fb18` into temporary directories. A matching virtual profile enables the minimum commissioning gates needed for each motion test. The original has no Protocol 2 negotiation or confirmation, so the comparison sends a framed Protocol 1 HOME and observes its direct home result. The intermediate and current builds use the standalone Python Protocol 2 session. The archived probes use the regression adapter corresponding to their revision. Mutations change only disposable source copies.

To repeat only the historical and mutation subprocesses without the interface, run `bash test/demo/compare.sh`. To run a particular named check, use for example `bash test/run-simulation.sh survey tracking`. No demonstration process builds an upload target.
