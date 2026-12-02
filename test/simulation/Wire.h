#pragma once
#include <Arduino.h>
struct WirePort {
    unsigned long timeout = 0;
    bool timedOut = false;
    uint8_t reg = 0;
    void begin() {}
    void setWireTimeout(unsigned long value, bool) { timeout = value; }
    bool getWireTimeoutFlag() { return timedOut; }
    void clearWireTimeoutFlag() { timedOut = false; }
    void beginTransmission(uint8_t);
    size_t write(uint8_t);
    uint8_t endTransmission();
    uint8_t requestFrom(uint8_t, uint8_t);
    int read();
};
extern WirePort Wire;
