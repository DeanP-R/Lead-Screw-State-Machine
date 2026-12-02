#pragma once
#include <Wire.h>
extern bool missing, badRange, busStall, measurementTimeout;
extern uint16_t rangeMm;
constexpr uint8_t VL6180X_ERROR_NONE = 0;
struct VL6180X {
    enum { IDENTIFICATION__MODEL_ID };
    uint8_t last_status = 0;
    void setTimeout(uint16_t) {}
    uint8_t getAddress() { return 0x29; }
    uint8_t getScaling() { return 1; }
    uint8_t readReg(int) { return missing ? 0xFF : 0xB4; }
    void init() {}
    void configureDefault() {}
    uint16_t readRangeSingleMillimeters() { if (busStall) Wire.timedOut = true; return rangeMm; }
    bool timeoutOccurred() { return measurementTimeout; }
    uint8_t readRangeStatus() { return badRange ? 7 : 0; }
};
