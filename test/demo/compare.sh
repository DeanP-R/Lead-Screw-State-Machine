#!/usr/bin/env bash
# Keep archived and deliberately broken source out of the working tree.
set -euo pipefail
cd "$(dirname "$0")/../.."
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
ulimit -c 0
mkdir "$work/original" "$work/mutant"
git diff --exit-code 4621f8c 3143fa7 -- src include
git archive 3143fa7 | tar -x -C "$work/original"
printf '\nArchived regression probes against firmware 4621f8c\n'
EXPECT_FAILURE=1 bash "$work/original/test/run-simulation.sh" >"$work/baseline-output" 2>&1
cat "$work/baseline-output"
[[ $(grep -c 'Assertion .*failed' "$work/baseline-output") == 5 ]]
printf '\nSame named checks against intermediate firmware 11d02ea\n'
mkdir "$work/intermediate"
git archive 11d02ea | tar -x -C "$work/intermediate"
cp test/run-simulation.sh "$work/intermediate/test/run-simulation.sh"
bash "$work/intermediate/test/run-simulation.sh" wire stationary-home reverse survey tracking
printf '\nSame named checks against current firmware\n'
mkdir "$work/current"
git archive 2c4fb18 | tar -x -C "$work/current"
cp test/run-simulation.sh "$work/current/test/run-simulation.sh"
bash "$work/current/test/run-simulation.sh" wire stationary-home reverse survey tracking

for mutation in survey tracking; do
    cp -a "$work/current/"{include,src,test} "$work/mutant/"
    python3 - "$work/mutant/src/state_machine.cpp" "$mutation" <<'PY'
from pathlib import Path
import sys
path = Path(sys.argv[1])
source = path.read_text()
if sys.argv[2] == "survey":
    start = source.index("RequestResult requestMoveRelative")
    end = source.index("RequestResult requestStartTracking", start)
    method = source[start:end]
    gate = "    if (state != LifterState::Idle) return RequestResult::Busy;\n"
    assert method.count(gate) == 1
    source = source[:start] + method.replace(gate, "") + source[end:]
else:
    old = "        if (!hasFreshValidDistance(now))\n"
    assert source.count(old) == 1
    source = source.replace(old, "        if (!trackingMove && !hasFreshValidDistance(now))\n")
path.write_text(source)
PY
    printf '\nIsolated mutation \xE2\x80\x94 %s\n' "$mutation"
    set +e
    bash "$work/mutant/test/run-simulation.sh" "$mutation" >"$work/output" 2>&1
    status=$?
    set -e
    cat "$work/output"
    if [[ $status != 134 ]] || ! grep -q 'Assertion .*failed' "$work/output"; then
        echo "Expected the named assertion to reject this mutant" >&2
        exit 1
    fi
    printf 'Mutation detected. Original checkout and production source unchanged.\n'
    mkdir "$work/prior-$mutation"
    mv "$work/mutant/"{include,src,test} "$work/prior-$mutation/"
done
