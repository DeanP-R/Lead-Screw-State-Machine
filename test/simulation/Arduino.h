#pragma once

#include <stddef.h>
#include <stdint.h>
constexpr int LOW = 0, HIGH = 1, OUTPUT = 1;
constexpr unsigned long F_CPU = 16000000UL;
unsigned long millis();
void digitalWrite(uint8_t pin, int value);
void pinMode(uint8_t pin, int mode);
void analogWrite(uint8_t pin, int value);
struct SerialPort {
    void begin(unsigned long);
    int available();
    int read();
    int availableForWrite();
    size_t write(const uint8_t*, size_t);
};
extern SerialPort Serial;
