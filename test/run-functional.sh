#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
build=$(mktemp -d)
trap 'rm -rf "$build"' EXIT
for profile in tracking survey jog inhibited original-default original-tracking; do
    bash test/build-virtual-lifter.sh "$build/$profile" "$profile"
done
git show 4621f8c:val/packet_sender_test.py > "$build/legacy_sender.py"
"$build/tracking" --homing-sweep
"$build/tracking" --adverse-tracking
"$build/tracking" --cycles "${LIFTER_CYCLES:-3000}"
PYTHONDONTWRITEBYTECODE=1 python3 test/virtual_integration.py \
    "$build"/{tracking,survey,jog,inhibited,original-default,original-tracking,legacy_sender.py}
