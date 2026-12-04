#pragma once

#include <Arduino.h>

namespace Config
{
    constexpr uint8_t MOTOR_EN = 9;
    constexpr uint8_t MOTOR_A = 4;
    constexpr uint8_t MOTOR_B = 7;
    constexpr uint8_t ENCODER_A = 3;
    constexpr uint8_t ENCODER_B = 6;
    constexpr uint32_t SERIAL_BAUDRATE = 115200;

    // Automatic movement remains inhibited until physical commissioning.
    constexpr bool COMMISSIONING_COMPLETE = false;
    constexpr bool MOTOR_DIRECTION_VERIFIED = true;
    constexpr bool HOMING_VERIFIED = false; // Reverify the revised seek on hardware.
    constexpr bool TRAVEL_LIMITS_VERIFIED = false;
    constexpr bool FEEDBACK_DIRECTION_VERIFIED = false;
    constexpr bool AUTO_HOME_ON_STARTUP = false;
    constexpr bool AUTO_TRACK_ON_STARTUP = false;
    static_assert(!AUTO_TRACK_ON_STARTUP, "Tracking requires confirmed home and explicit START");
    // Temporarily enable only for supervised, short direction-check jogs.
    constexpr bool COMMISSIONING_JOG_ENABLED = false;
    constexpr long COMMISSIONING_MAX_JOG_COUNTS = 500;

    // Supervised, post-home range survey. Expand the provisional minimum only
    // in reviewed stages; zero is the backed-off home position.
    constexpr bool TRAVEL_SURVEY_ENABLED = false;
    constexpr long TRAVEL_SURVEY_MIN_COUNTS = -6000;
    constexpr long TRAVEL_SURVEY_MAX_COUNTS = 0;
    constexpr long TRAVEL_SURVEY_MAX_STEP_COUNTS = 500;
    constexpr unsigned long TRAVEL_SURVEY_STALL_TIME_MS = 500;
    constexpr unsigned long TRAVEL_SURVEY_TIMEOUT_MS = 3000;

    static_assert(TRAVEL_SURVEY_MIN_COUNTS <= TRAVEL_SURVEY_MAX_COUNTS,
                  "Travel survey envelope is reversed");
    static_assert(TRAVEL_SURVEY_MAX_COUNTS <= 0,
                  "Travel survey must not move above backed-off home zero");
    static_assert(TRAVEL_SURVEY_MAX_STEP_COUNTS > 0,
                  "Travel survey step must be positive");
    static_assert(!TRAVEL_SURVEY_ENABLED ||
                  (!AUTO_HOME_ON_STARTUP && !AUTO_TRACK_ON_STARTUP),
                  "Travel survey forbids automatic homing/tracking");
    static_assert(!TRAVEL_SURVEY_ENABLED || !COMMISSIONING_COMPLETE,
                  "Travel survey is commissioning-only");
    static_assert(!TRAVEL_SURVEY_ENABLED || !TRAVEL_LIMITS_VERIFIED,
                  "Travel survey and final verified limits are mutually exclusive");

    constexpr int8_t HOME_SEEK_ENCODER_DIRECTION = 1;
    // +1: positive motion increases distance; -1: decreases it; 0: unknown.
    constexpr int8_t DISTANCE_CHANGE_PER_POSITIVE_MOTION = 0;

    // Conservative placeholders. They are unusable while verification is false.
    constexpr long TRAVEL_MIN_COUNTS = -5000;
    constexpr long TRAVEL_MAX_COUNTS = 0;

    constexpr uint8_t MOTOR_START_PWM = 230;
    constexpr uint8_t MOTOR_RUN_PWM = 185;
    constexpr uint8_t MOTOR_HOMING_PWM = 165;
    constexpr uint8_t MOTOR_APPROACH_PWM = 140;
    constexpr uint8_t MOTOR_MIN_PWM = 120;
    constexpr unsigned long MOTOR_START_BOOST_MS = 120;
    constexpr unsigned long MOTOR_RAMP_INTERVAL_MS = 20;
    constexpr uint8_t MOTOR_RAMP_STEP = 5;
    constexpr uint8_t CONTROL_CUTOFF_MS = 150;
    constexpr uint32_t COMMUNICATION_TIMEOUT_MS = 1500;
    constexpr unsigned long MOTOR_COMMAND_TIMEOUT_MS = 8000;

    constexpr long MOVE_TOLERANCE_COUNTS = 5;
    // OFF-line bounds for coasting moves, pending physical characterization.
    constexpr long MOVE_SETTLED_TOLERANCE_COUNTS = 30;
    constexpr long MOVE_MAX_COAST_COUNTS = 40;
    constexpr unsigned long MOVE_QUIET_MS = 80;
    constexpr unsigned long MOVE_SETTLE_TIMEOUT_MS = 400;
    constexpr long MOVE_MIN_PROGRESS_COUNTS = 5;
    constexpr long MOVE_DECEL_WINDOW_COUNTS = 50;
    constexpr unsigned long MOVE_STALL_TIME_MS = 500;
    constexpr unsigned long MOVE_TIMEOUT_MS = 8000;

    constexpr long HOME_BACKOFF_COUNTS = 320;
    constexpr long HOME_MAX_SEEK_COUNTS = 9000;
    constexpr long HOME_INITIAL_MOVEMENT_COUNTS = 20;
    constexpr long HOME_MIN_PROGRESS_COUNTS = 5;
    constexpr long HOME_REVERSE_LIMIT_COUNTS = 20;
    constexpr unsigned long HOME_REVERSE_GRACE_MS = 150;
    constexpr unsigned long HOME_INITIAL_STALL_MS = 1000;
    constexpr unsigned long HOME_STALL_MS = 500;
    constexpr unsigned long HOME_SEEK_TIMEOUT_MS = 12000;
    constexpr unsigned long HOME_SEEK_MOTOR_TIMEOUT_MS = 12250;
    constexpr unsigned long HOME_BACKOFF_TIMEOUT_MS = 2500;
    constexpr unsigned long HOME_SETTLE_MS = 100;
    constexpr unsigned long HOME_SETTLE_TIMEOUT_MS = 500;

    constexpr uint16_t TARGET_STANDOFF_MM = 10;
    constexpr uint16_t TRACKING_DEADBAND_MM = 2;
    constexpr uint16_t TRACKING_HOLD_HYSTERESIS_MM = 1;
    constexpr uint8_t SENSOR_FILTER_SAMPLES = 5;
    constexpr uint8_t SENSOR_VALID_SAMPLES_REQUIRED = 3;
    constexpr unsigned long SENSOR_SAMPLE_INTERVAL_MS = 100;
    constexpr unsigned long SENSOR_TIMEOUT_MS = 1000;
    constexpr uint16_t SENSOR_IO_TIMEOUT_MS = 50;
    constexpr uint32_t WIRE_TIMEOUT_US = 3000;
    static_assert(SENSOR_FILTER_SAMPLES > 0 && SENSOR_FILTER_SAMPLES <= 127,
                  "Invalid median size");
    static_assert(SENSOR_VALID_SAMPLES_REQUIRED > 0 &&
                  SENSOR_VALID_SAMPLES_REQUIRED <= SENSOR_FILTER_SAMPLES,
                  "Invalid sensor streak");
    static_assert(TRAVEL_MIN_COUNTS < TRAVEL_MAX_COUNTS &&
                  TRAVEL_MIN_COUNTS <= 0 && TRAVEL_MAX_COUNTS >= 0,
                  "Invalid referenced travel");
    static_assert(HOME_SEEK_ENCODER_DIRECTION == 1 || HOME_SEEK_ENCODER_DIRECTION == -1,
                  "Invalid home direction");
    constexpr uint8_t SENSOR_I2C_ADDRESS = 0x29;
    // Provisional estimate from the extended survey, pending calibration.
    constexpr long ENCODER_COUNTS_PER_MM = 100;
    constexpr long TRACKING_MIN_CORRECTION_COUNTS = 80;
    constexpr long TRACKING_MAX_CORRECTION_COUNTS = 150;
    constexpr unsigned long TRACKING_SETTLE_MS = 150;
    constexpr uint8_t TRACKING_MAX_NON_IMPROVING_CORRECTIONS = 8;
    constexpr uint16_t TRACKING_MIN_IMPROVEMENT_MM = 2;

    static_assert(MOVE_MIN_PROGRESS_COUNTS > 0 && HOME_MIN_PROGRESS_COUNTS > 0 &&
                  TRACKING_MIN_CORRECTION_COUNTS > 0 &&
                  TRACKING_MAX_CORRECTION_COUNTS >= TRACKING_MIN_CORRECTION_COUNTS &&
                  ENCODER_COUNTS_PER_MM > 0, "Invalid motion thresholds");

    constexpr unsigned long TELEMETRY_INTERVAL_MS = 100;

    static_assert(WIRE_TIMEOUT_US > 0 && SENSOR_IO_TIMEOUT_MS > 0 &&
                  SENSOR_TIMEOUT_MS > SENSOR_SAMPLE_INTERVAL_MS &&
                  CONTROL_CUTOFF_MS > 0 && COMMUNICATION_TIMEOUT_MS > CONTROL_CUTOFF_MS,
                  "Invalid timeout configuration");
    static_assert(HOME_BACKOFF_COUNTS > 0 && HOME_MAX_SEEK_COUNTS >= HOME_INITIAL_MOVEMENT_COUNTS &&
                  HOME_INITIAL_MOVEMENT_COUNTS >= HOME_MIN_PROGRESS_COUNTS &&
                  MOVE_TIMEOUT_MS > MOVE_STALL_TIME_MS &&
                  TRAVEL_SURVEY_TIMEOUT_MS > TRAVEL_SURVEY_STALL_TIME_MS,
                  "Invalid homing or movement bounds");
}
