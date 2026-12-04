#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
ulimit -c 0
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
cp -a src include test "$work/"
while IFS='@' read -r file before after scenario; do
    cp "$file" "$work/$file"
    python3 - "$work/$file" "$before" "$after" <<'PY'
from pathlib import Path
import sys
file = Path(sys.argv[1])
before, after = sys.argv[2:]
source = file.read_text()
assert source.count(before) == 1, before
file.write_text(source.replace(before, after))
PY
    set +e
    bash "$work/test/run-simulation.sh" "$scenario" >"$work/result" 2>&1
    status=$?
    set -e
    if [[ $status != 134 ]] || ! rg -q 'Assertion .*failed' "$work/result"; then
        cat "$work/result"
        echo "Mutation escaped or failed to build: $scenario" >&2
        exit 1
    fi
    echo "Mutation detected by $scenario"
    cp "$file" "$work/$file"
done <<'MUTATIONS'
src/state_machine.cpp@< Config::MOVE_QUIET_MS@< 1U@settling
src/state_machine.cpp@const bool usable = hasFreshValidDistance(now);@const bool usable = trackingMove || hasFreshValidDistance(now);@tracking
src/homing.cpp@>= Config::HOME_SEEK_TIMEOUT_MS@>= Config::HOME_SEEK_MOTOR_TIMEOUT_MS@home-timeout
src/protocol.cpp@if (frame[8] != crc8(&frame[1], 7)) return DecodeStatus::InvalidCrc;@if (frame[8] != crc8(&frame[1], 7) && frame[7] == 0) return DecodeStatus::InvalidCrc;@crc-coverage
src/state_machine.cpp@telemetryEnabled = enabled;@telemetryEnabled = enabled || telemetryEnabled;@telemetry-off
MUTATIONS
