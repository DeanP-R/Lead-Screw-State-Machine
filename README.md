# ACFM lead-screw lifter firmware

This branch contains the safety-oriented replacement firmware reconstructed from the older PlatformIO source, two identical flash backups, the existing Python monitor/logger and October–November 2026 CSV telemetry.

The recovered binary was **not** converted back into original C++ source. Binary analysis established the compatibility contract, but embedded VL53L0X strings were initially over-interpreted as hardware identification. Physical inspection has since confirmed that the installed sensor is a **VL6180X**, and the replacement now uses its native driver and status model.

Safety defaults deliberately inhibit all automatic motion. Commissioning flags, feedback sign, homing direction and encoder limits in [config.hpp](include/config.hpp) must be established on the mechanism before tracking can be enabled.

## Documents

- [Offline development report and verification results](docs/offline-commissioning-report.md)
- [Commissioning commit baseline](docs/offline-baseline.md)
- [Reconstruction evidence and implementation plan](docs/reconstruction.md)
- [Architecture, state machine, motor, homing and tracking](docs/architecture.md)
- [Binary serial protocol and diagnostics](docs/protocol.md)
- [Fault codes and recovery](docs/faults.md)
- [Pre-change baseline](docs/reliability-baseline.md)
- [Configuration reference and commissioning procedure](docs/commissioning.md)
- [Engineering audit, verification matrix, and hardware checklist](docs/validation.md)
- [Interactive verification demonstration](docs/interactive-demo.md)
- [Virtual lifter and pseudo-terminal workflow](docs/virtual-lifter.md)
- [Functional verification, original failure investigation and AVR review](docs/functional-verification.md)
- [Diagnostic console examples](docs/console-examples.md)

## Build and host tests

```bash
bash test/verify.sh
SANITIZERS=1 bash test/verify.sh
```

The suite includes native Unity, Python protocol and decoder tests, production C++ simulation and deterministic random testing. To use an installed Unity source directly, set `UNITY_SRC=.pio/libdeps/native/Unity/src`.

Use `python3 val/lifter_diagnostics.py PORT` to inspect diagnostics. The optional `--console` mode supports commands and sends keepalives. Add `--csv NEW.csv` for timestamped telemetry and motion events. Use `--events FILE` on the UART owner and `--follow FILE` on an observer to monitor without opening a second serial connection. A HOME candidate requires independent physical confirmation before referenced motion. Opening the port may reset the Nano.

The offline build is ready for staged, supervised bench testing using the commissioning procedure above. No hardware upload or physical validation was performed during offline development.
