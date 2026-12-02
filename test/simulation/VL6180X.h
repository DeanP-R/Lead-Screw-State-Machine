#pragma once
#include <Wire.h>
constexpr uint8_t VL6180X_ERROR_NONE = 0;
struct VL6180X {
    enum {
        IDENTIFICATION__MODEL_ID, SYSTEM__INTERRUPT_CONFIG_GPIO,
        SYSTEM__INTERRUPT_CLEAR, SYSRANGE__START, RESULT__INTERRUPT_STATUS_GPIO,
        RESULT__RANGE_STATUS, RESULT__RANGE_VAL
    };
    uint8_t last_status = 0;
    uint8_t getScaling() { return 1; }
    void init() { last_status = 0; }
    void configureDefault();
#ifdef BASELINE_FIRMWARE
    void setTimeout(uint16_t) {}
    uint8_t getAddress() { return 0x29; }
    uint8_t readReg(uint16_t);
    uint16_t readRangeSingleMillimeters();
    bool timeoutOccurred();
    uint8_t readRangeStatus();
#endif
};
