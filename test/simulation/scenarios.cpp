#include <cassert>
#include <cstdio>
#include <cstring>
#include <deque>
#include "Arduino.h"
#include "Wire.h"
#include "comms.hpp"
#include "config.hpp"
#include "encoder.hpp"
void setup();
void loop();
#include "state_machine.hpp"

SerialPort Serial;
WirePort Wire;
bool missing = false, badRange = false, busStall = false, measurementTimeout = false;
uint16_t rangeMm = 30;
static uint32_t now = 0;
static long position = 0;
static int pwm = 0;
static int txSpace = 63;
static std::deque<uint8_t> rx, tx;
unsigned long millis() { return now; }
void digitalWrite(uint8_t, int) {}
void pinMode(uint8_t, int) {}
void analogWrite(uint8_t pin, int value) { if (pin == Config::MOTOR_EN) pwm = value; }
void SerialPort::begin(unsigned long) {}
int SerialPort::available() { return static_cast<int>(rx.size()); }
int SerialPort::read() { const auto byte = rx.front(); rx.pop_front(); return byte; }
int SerialPort::availableForWrite() { return txSpace; }
size_t SerialPort::write(const uint8_t* bytes, size_t size)
{
    assert(txSpace >= static_cast<int>(size));
    tx.insert(tx.end(), bytes, bytes + size);
    return size;
}
void initialiseEncoder() { position = 0; }
long getEncoderPosition() { return position; }
void setEncoderPosition(long value) { position = value; }

static void tick(uint32_t time) { now = time; loop(); }
static void stationaryHome()
{
    assert(requestHoming(1, now) == RequestResult::Accepted && pwm > 0);
    tick(now + 1000);
    assert(getLifterState() == LifterState::Fault);
    assert(getFaultCode() == FaultCode::HomingSeekNoMovement && pwm == 0);
}

static void reachCandidate()
{
    assert(requestHoming(1, now) == RequestResult::Accepted && pwm > 0);
    setEncoderPosition(25);
    tick(now + 50);
    tick(now + 500);
    tick(now + 100);
    setEncoderPosition(-295);
    tick(now + 100);
    tick(now + 100);
}

int main(int argc, char** argv)
{
    assert(argc == 2);
    setup();
    const char* test = argv[1];
    if (!std::strcmp(test, "wire")) {
        assert(Wire.timeout > 0);
    } else if (!std::strcmp(test, "stationary-home")) {
        stationaryHome();
    } else if (!std::strcmp(test, "reverse")) {
        testBeginMove(-100, now);
        setEncoderPosition(-30);
        tick(100);
        setEncoderPosition(-10);
        tick(200);
        assert(getLifterState() == LifterState::Fault && pwm == 0);
    } else {
        reachCandidate();
        assert(getLifterState() != LifterState::Fault);
#ifdef HOME_CONFIRMATION
        assert(confirmHome(1, now) == RequestResult::Accepted);
#endif
        if (!std::strcmp(test, "survey")) {
            assert(requestMoveRelative(2, -100, now) == RequestResult::Accepted && pwm > 0);
            assert(requestMoveRelative(3, -50, now) == RequestResult::Busy);
        } else if (!std::strcmp(test, "tracking")) {
            tick(now + 100); tick(now + 100); tick(now + 100);
            assert(requestStartTracking(2, now) == RequestResult::Accepted);
            tick(now);
            assert(pwm > 0);
            badRange = true;
            tick(now + 100);
            assert(pwm == 0);
        } else {
            return 2;
        }
    }
    std::puts(test);
}
