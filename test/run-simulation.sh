#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
build=$(mktemp -d)
trap 'rm -rf "$build"' EXIT
cp include/*.hpp "$build"
for profile in survey tracking jog; do
    cp include/config.hpp "$build/"
    sed -i '/constexpr bool \(MOTOR_DIRECTION_VERIFIED\|HOMING_VERIFIED\)/s/false/true/' "$build/config.hpp"
    if [[ $profile == survey ]]; then
        sed -i '/constexpr bool TRAVEL_SURVEY_ENABLED/s/false/true/' "$build/config.hpp"
        scenarios=(wire stationary-home reverse survey sensor-startup cutoff communication lost-home encoder settling stop-settling coast-fault settle-timeout lease-settling bounds rollover obstruction home-timeout home-envelope home-backoff-settle backoff serial crc-coverage telemetry-off invalid-state stop-reset-survey lost-survey fuzz)
    elif [[ $profile == tracking ]]; then
        sed -i '/constexpr bool TRAVEL_SURVEY_ENABLED/s/true/false/' "$build/config.hpp"
        sed -i -e '/constexpr bool \(COMMISSIONING_COMPLETE\|TRAVEL_LIMITS_VERIFIED\|FEEDBACK_DIRECTION_VERIFIED\)/s/false/true/' -e '/DISTANCE_CHANGE_PER_POSITIVE_MOTION = 0/s/= 0/= 1/' "$build/config.hpp"
        scenarios=(tracking sensor-io tracking-invalid-start stale lost-tracking stop-reset-tracking fuzz)
    else
        sed -i '/constexpr bool COMMISSIONING_JOG_ENABLED/s/false/true/' "$build/config.hpp"
        scenarios=(jog)
    fi
    selected=()
    for scenario in "${scenarios[@]}"; do
        if [[ $# == 0 || " $* " == *" $scenario "* ]]; then selected+=("$scenario"); fi
    done
    if [[ ${#selected[@]} == 0 ]]; then continue; fi
    "${CXX:-c++}" -std=c++11 -Wall -Wextra -Werror -DUNIT_TEST ${SANITIZE_FLAGS:-} ${SIM_FLAGS:-} \
        -I test/simulation -I "$build" src/{main,comms,protocol,command_handler,control_logic,state_machine,motor_driver,homing,tracking,distance_sensor}.cpp \
        test/simulation/scenarios.cpp -o "$build/simulation"
    for scenario in "${selected[@]}"; do
        "$build/simulation" "$scenario"
    done
done
