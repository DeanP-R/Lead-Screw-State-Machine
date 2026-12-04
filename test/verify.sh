#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
pio run -e nanoatmega328
bash test/check-avr-cutoff.sh
if [[ -z ${UNITY_SRC:-} && -f .pio/libdeps/native/Unity/src/unity.c ]]; then
    UNITY_SRC=.pio/libdeps/native/Unity/src
fi
if [[ -n ${UNITY_SRC:-} ]]; then
    build=$(mktemp -d)
    trap 'rm -rf "$build"' EXIT
    "${CC:-cc}" -I "$UNITY_SRC" -c "$UNITY_SRC/unity.c" -o "$build/unity.o"
    "${CXX:-c++}" -std=c++11 -Wall -Wextra -Werror -DUNIT_TEST \
        -I "$UNITY_SRC" -I test/support -I include src/{protocol,control_logic,state_machine}.cpp \
        test/test_native/{mock_hardware,test_protocol_control}.cpp "$build/unity.o" -o "$build/native"
    "$build/native"
else
    pio test -e native
fi
PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s test -p 'test_*.py' -v
bash test/run-simulation.sh
bash test/run-functional.sh
bash test/run-mutations.sh
if [[ ${SANITIZERS:-0} == 1 ]]; then
    ASAN_OPTIONS=${ASAN_OPTIONS:-detect_leaks=0} \
        SANITIZE_FLAGS='-fsanitize=address,undefined -fno-omit-frame-pointer -fno-pie -no-pie' \
        bash test/run-simulation.sh
fi
