#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
build=$(mktemp -d)
trap 'rm -rf "$build"' EXIT
cp include/*.hpp "$build"
for profile in survey tracking; do
    cp include/config.hpp "$build/"
    sed -i '/constexpr bool \(MOTOR_DIRECTION_VERIFIED\|HOMING_VERIFIED\)/s/false/true/' "$build/config.hpp"
    if [[ $profile == survey ]]; then
        sed -i '/constexpr bool TRAVEL_SURVEY_ENABLED/s/false/true/' "$build/config.hpp"
        scenarios=(wire stationary-home reverse survey)
    else
        sed -i -e '/constexpr bool \(COMMISSIONING_COMPLETE\|TRAVEL_LIMITS_VERIFIED\|FEEDBACK_DIRECTION_VERIFIED\)/s/false/true/' -e '/DISTANCE_CHANGE_PER_POSITIVE_MOTION = 0/s/= 0/= 1/' "$build/config.hpp"
        scenarios=(tracking)
    fi
    "${CXX:-c++}" -std=c++11 -Wall -Wextra -Werror -DUNIT_TEST ${SANITIZE_FLAGS:-} ${SIM_FLAGS:-} \
        -I test/simulation -I "$build" src/{main,comms,protocol,command_handler,control_logic,state_machine,motor_driver,homing,tracking,distance_sensor}.cpp \
        test/simulation/scenarios.cpp -o "$build/simulation"
    for scenario in "${scenarios[@]}"; do
        if [[ ${EXPECT_FAILURE:-0} == 1 ]]; then
            if "$build/simulation" "$scenario"; then exit 1; fi
        else
            "$build/simulation" "$scenario"
        fi
    done
done
