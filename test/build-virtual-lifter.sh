#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
output=${1:?output executable path}
profile=${2:-tracking}
revision=${3:-}
build=$(mktemp -d)
trap 'rm -rf "$build"' EXIT
source_dir=src
mode=(-DUNIT_TEST)
if [[ $profile == original-* ]]; then
    mkdir "$build/original"
    git archive 4621f8c | tar -x -C "$build/original"
    cp "$build/original/include/"*.hpp "$build/"
    source_dir="$build/original/src"
    mode=(-DBASELINE_FIRMWARE)
    profile=${profile#original-}
elif [[ -n $revision ]]; then
    mkdir "$build/revision"
    git archive "$revision" | tar -x -C "$build/revision"
    cp "$build/revision/include/"*.hpp "$build/"
    source_dir="$build/revision/src"
else
    cp include/*.hpp "$build/"
fi
case "$profile" in
    tracking)
        sed -i '/constexpr bool TRAVEL_SURVEY_ENABLED/s/true/false/' "$build/config.hpp"
        sed -i -e '/constexpr bool \(MOTOR_DIRECTION_VERIFIED\|HOMING_VERIFIED\|COMMISSIONING_COMPLETE\|TRAVEL_LIMITS_VERIFIED\|FEEDBACK_DIRECTION_VERIFIED\)/s/false/true/' \
            -e '/DISTANCE_CHANGE_PER_POSITIVE_MOTION = 0/s/= 0/= 1/' "$build/config.hpp"
        ;;
    survey) sed -i '/constexpr bool \(MOTOR_DIRECTION_VERIFIED\|HOMING_VERIFIED\|TRAVEL_SURVEY_ENABLED\)/s/false/true/' "$build/config.hpp" ;;
    jog) sed -i '/constexpr bool COMMISSIONING_JOG_ENABLED/s/false/true/' "$build/config.hpp" ;;
    inhibited) sed -i '/constexpr bool MOTOR_DIRECTION_VERIFIED/s/true/false/' "$build/config.hpp" ;;
    default) ;;
    *) exit 2 ;;
esac
if rg -q 'ENCODER_COUNTS_PER_MM' "$build/config.hpp"; then
    mode+=(-DLIFTER_ENCODER_SCALE=ENCODER_COUNTS_PER_MM)
else
    mode+=(-DLIFTER_ENCODER_SCALE=TRACKING_COUNTS_PER_MM -DLIFTER_LEGACY_PLANT)
fi
"${CXX:-c++}" -std=c++11 "${mode[@]}" -O2 -Wall -Wextra -Werror ${SANITIZE_FLAGS:-} \
    -I test/simulation -I "$build" "$source_dir"/{main,comms,protocol,command_handler,control_logic,state_machine,motor_driver,homing,tracking,distance_sensor}.cpp \
    test/simulation/plant.cpp -o "$output"
