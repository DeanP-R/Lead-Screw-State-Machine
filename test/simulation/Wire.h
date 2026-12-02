#pragma once
#include <Arduino.h>
#define WIRE_HAS_TIMEOUT 1
struct WirePort {
    unsigned long timeout = 0;
    bool timedOut = false;
    void begin() {}
    void setWireTimeout(unsigned long value, bool) { timeout = value; }
    bool getWireTimeoutFlag() { return timedOut; }
    void clearWireTimeoutFlag() { timedOut = false; }
};
extern WirePort Wire;
