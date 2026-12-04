#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
objdump=${AVR_OBJDUMP:-${PLATFORMIO_CORE_DIR:-$HOME/.platformio}/packages/toolchain-atmelavr/bin/avr-objdump}
firmware=${1:-.pio/build/nanoatmega328/firmware.elf}
vector=$("$objdump" -d "$firmware" | sed -n '/<__vector_7>:/,/^$/p')
for instruction in 'cbi[[:space:]]+0x05, 1' 'lds[[:space:]].*0x0080' \
    'andi[[:space:]].*0x3F' 'sts[[:space:]]+0x0080' 'reti'; do
    if ! rg -qi "$instruction" <<< "$vector"; then
        echo "Timer2 compare ISR missing expected instruction: $instruction" >&2
        exit 1
    fi
done
echo "AVR Timer2 compare ISR clears the D9 latch and disconnects OC1A compare output"
