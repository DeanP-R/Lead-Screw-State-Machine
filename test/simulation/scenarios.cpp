#include <cassert>
#include <cstdio>
#include <cstring>
#include <deque>
#include <cstdlib>
#include <vector>
#include "distance_sensor.hpp"
#include "homing.hpp"
#include "motor_driver.hpp"
#include "Arduino.h"
#include "VL6180X.h"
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
static bool initFailure = false;
static uint8_t wireBytes = 0;
void VL6180X::configureDefault() { last_status = initFailure ? 2 : 0; }
void WirePort::beginTransmission(uint8_t) { wireBytes = 0; }
size_t WirePort::write(uint8_t byte) { if (++wireBytes == 2) reg = byte; return 1; }
uint8_t WirePort::endTransmission()
{
    if (busStall) { timedOut = true; return 5; }
    return 0;
}
uint8_t WirePort::requestFrom(uint8_t, uint8_t size) { return size; }
int WirePort::read()
{
    switch (reg)
    {
        case VL6180X::IDENTIFICATION__MODEL_ID: return missing ? 0xFF : 0xB4;
        case VL6180X::SYSTEM__INTERRUPT_CONFIG_GPIO: return 0x24;
        case VL6180X::RESULT__INTERRUPT_STATUS_GPIO: return measurementTimeout ? 0 : 4;
        case VL6180X::RESULT__RANGE_STATUS: return badRange ? 0x70 : 0;
        case VL6180X::RESULT__RANGE_VAL: return rangeMm;
        default: return -1;
    }
}
static uint32_t now = 0;
static long position = 0;
static int pwm = 0;
static int txSpace = 63;
static bool encoderOverflow = false;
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
bool zeroEncoderIfAt(long expected)
{
    if (encoderOverflow || position != expected) return false;
    position = 0;
    return true;
}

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

static void queue(Command command, uint8_t sequence, int32_t value = 0)
{
    const Packet packet(static_cast<uint8_t>(command), sequence, value, 0);
    uint8_t frame[Protocol::PacketLength];
    Protocol::encode(packet, frame);
    rx.insert(rx.end(), frame, frame + sizeof(frame));
}

static Packet readResponse()
{
    assert(tx.size() >= Protocol::PacketLength);
    uint8_t frame[Protocol::PacketLength];
    for (auto& byte : frame) { byte = tx.front(); tx.pop_front(); }
    Packet packet;
    assert(Protocol::decode(frame, packet) == Protocol::DecodeStatus::Valid);
    return packet;
}

static void expectFault(FaultCode code)
{
    assert(pwm == 0 && !isHomed());
    assert(getLifterState() == LifterState::Fault && getFaultCode() == code);
    assert(requestMoveRelative(70, -10, now) == RequestResult::InvalidState);
    assert(requestHoming(70, now) == RequestResult::InvalidState);
}

static void reference()
{
    reachCandidate();
    assert(pwm == 0 && !isHomed());
    assert(getLifterState() == LifterState::HomeCandidate);
    assert(confirmHome(99, now) == RequestResult::InvalidState);
    assert(confirmHome(1, now) == RequestResult::Accepted && isHomed());
}

static void startTrackedMove()
{
    reference();
    tick(now + 100); tick(now + 100); tick(now + 100);
    assert(requestStartTracking(2, now) == RequestResult::Accepted);
    tick(now);
    assert(pwm > 0);
}

static void communicationTimeout()
{
    setEncoderPosition(-100);
    testBeginMove(-500, now);
    while (now < Config::COMMUNICATION_TIMEOUT_MS - 1)
    {
        setEncoderPosition(getEncoderPosition() - 5);
        const uint32_t next = now + 100;
        tick(next < Config::COMMUNICATION_TIMEOUT_MS ? next :
             Config::COMMUNICATION_TIMEOUT_MS - 1);
    }
    assert(pwm > 0);
    queue(Command::Ping, 3);
    tick(Config::COMMUNICATION_TIMEOUT_MS);
    expectFault(FaultCode::CommunicationTimeout);
}

static void assertStopAndReset()
{
    queue(Command::Stop, 200);
    tick(now);
    assert(pwm == 0 && getLifterState() == LifterState::Idle);
    setup();
    assert(pwm == 0 && !isHomed() && getLifterState() == LifterState::Idle);
}

static void stopAndResetModes(bool tracking)
{
    for (uint8_t phase = 0; phase < 3; ++phase)
    {
        for (bool stop : {false, true})
        {
            setup();
            assert(requestHoming(1, now) == RequestResult::Accepted);
            if (phase >= 1)
            {
                setEncoderPosition(25);
                tick(now + 50); tick(now + 500); tick(now + 100);
                assert(pwm > 0);
            }
            if (phase == 2)
            {
                setEncoderPosition(-295);
                tick(now + 100); tick(now + 100);
                assert(getLifterState() == LifterState::HomeCandidate);
            }
            if (stop) assertStopAndReset();
            else setup();
            assert(pwm == 0 && !isHomed());
        }
    }

    if (tracking) startTrackedMove();
    else
    {
        reference();
        assert(requestMoveRelative(3, -100, now) == RequestResult::Accepted);
    }
    assert(pwm > 0 && isHomed());
    assertStopAndReset();
    if (tracking) startTrackedMove();
    else
    {
        reference();
        assert(requestMoveRelative(3, -100, now) == RequestResult::Accepted);
    }
    setup();
    assert(pwm == 0 && !isHomed());
}

struct Event { uint32_t time, value; uint8_t kind; };
static std::vector<Event> events;
static uint32_t seed;
static void printEvents()
{
    std::fprintf(stderr, "Seed %u\n", seed);
    for (const auto& event : events)
        std::fprintf(stderr, "%u %u %u\n", event.time, event.kind, event.value);
}

static void fuzz()
{
    const char* requestedSeed = std::getenv("SIM_SEED");
    const uint32_t first = requestedSeed ? std::strtoul(requestedSeed, nullptr, 10) : 1;
    assert(first > 0 && first < UINT32_MAX);
    const uint32_t count = requestedSeed ? 1 : 20;
    for (uint32_t index = 0; index < count; ++index)
    {
        seed = first + index;
        uint32_t random = seed;
        busStall = badRange = false;
        now = UINT32_MAX - 500;
        setup();
        events.clear();
        rx.clear(); tx.clear();
        for (unsigned step = 0; step < 2000; ++step)
        {
            random ^= random << 13; random ^= random >> 17; random ^= random << 5;
            const uint8_t kind = random % 12;
            events.push_back({now, random, kind});
            switch (kind)
            {
                case 0: queue(Command::Home, random >> 8); break;
                case 1: queue(Command::Stop, random >> 8); break;
                case 2: queue(Command::Ping, random >> 8); break;
                case 3: queue(Command::MoveRelative, random >> 8, -int32_t((random >> 16) % 140)); break;
                case 4: queue(Command::StartTracking, random >> 8); break;
                case 5: queue(Command::ClearFault, random >> 8); break;
                case 6: for (uint8_t i = 0; i < 4; ++i) rx.push_back(random >> (8*i)); break;
                case 7: badRange = !badRange; break;
                case 8: setEncoderPosition(getEncoderPosition() + int32_t((random >> 16) % 40) - 20); break;
                case 9: setup(); break;
                case 10: queue(Command::GetDiagnostic, random >> 8, (random >> 16) % 25); break;
                case 11: busStall = !busStall; break;
            }
            if (rx.size() > 63) rx.resize(63);
            tick(now + ((random >> 16) % 125));
            const auto state = getLifterState();
            if ((pwm && state != LifterState::Moving && state != LifterState::Homing &&
                 state != LifterState::Tracking) ||
                (pwm && state == LifterState::Tracking && !hasFreshValidDistance(now)) ||
                (state == LifterState::Fault && isHomed()) ||
                (kind == 9 && (pwm || isHomed())))
            {
                printEvents();
                std::abort();
            }
            tx.clear();
        }
    }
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
        setEncoderPosition(-100);
        testBeginMove(-200, now);
        setEncoderPosition(-130);
        tick(100);
        setEncoderPosition(-110);
        tick(200);
        assert(getLifterState() == LifterState::Fault && pwm == 0);
    } else if (!std::strcmp(test, "survey")) {
        reference();
        assert(requestMoveRelative(2, -100, now) == RequestResult::Accepted && pwm > 0);
        assert(requestMoveRelative(3, -50, now) == RequestResult::Busy);
        assert(requestHoming(4, now) == RequestResult::Busy && isHomed());
        queue(Command::MoveRelative, 5, -10);
        queue(Command::Stop, 6);
        tick(now);
        assert(pwm == 0 && isHomed() && getLifterState() == LifterState::Idle);
    } else if (!std::strcmp(test, "tracking")) {
        startTrackedMove();
        badRange = true;
        tick(now + 100);
        assert(pwm == 0 && isHomed());
        tick(now + 100);
        tick(now + 799);
        assert(getLifterState() == LifterState::Tracking);
        tick(now + 1);
        expectFault(FaultCode::SensorTimeout);
        assert(!clearFault());
        badRange = false;
        tick(now + 100); tick(now + 100); tick(now + 100);
        assert(clearFault() && !isHomed() && pwm == 0);
    } else if (!std::strcmp(test, "sensor-startup")) {
        missing = true;
        setup();
        expectFault(FaultCode::SensorInitialisation);
        assert(!clearFault());
        missing = false;
        initFailure = true;
        assert(!clearFault());
        initFailure = false;
        assert(clearFault() && pwm == 0 && !isHomed());
    } else if (!std::strcmp(test, "jog")) {
        queue(Command::MoveRelative, 250, INT32_MIN);
        tick(1);
        assert(readResponse().flags == static_cast<uint8_t>(NackReason::OutOfRange));
        assert(!pwm && !isHomed());
        queue(Command::MoveRelative, 255, 95);
        tick(2);
        assert(readResponse().command == static_cast<uint8_t>(Response::Ack) && pwm > 0);
        queue(Command::Stop, 100);
        tick(3);
        assert(readResponse().command == static_cast<uint8_t>(Response::Ack) && !pwm);
        queue(Command::MoveRelative, 0, 95);
        tick(4);
        assert(readResponse().command == static_cast<uint8_t>(Response::Ack) && pwm > 0);
        for (uint32_t offset = 400; offset < Config::COMMUNICATION_TIMEOUT_MS; offset += 400)
        {
            setEncoderPosition(static_cast<int32_t>(offset / 80));
            tick(4 + offset);
            assert(pwm > 0 && !isHomed());
        }
        tick(4 + Config::COMMUNICATION_TIMEOUT_MS);
        expectFault(FaultCode::CommunicationTimeout);
    } else if (!std::strcmp(test, "stale")) {
        startTrackedMove();
        const auto lastValid = now;
        // Drive the state update while omitting the sensor task.
        for (uint32_t elapsed = 300; elapsed < Config::SENSOR_TIMEOUT_MS; elapsed += 300)
        {
            setEncoderPosition(-static_cast<int32_t>(elapsed / 60));
            now = lastValid + elapsed;
            updateStateMachine(now);
            assert(pwm > 0 && isHomed());
        }
        now = lastValid + Config::SENSOR_TIMEOUT_MS - 1;
        updateStateMachine(now);
        assert(pwm > 0);
        now = lastValid + Config::SENSOR_TIMEOUT_MS;
        updateStateMachine(now);
        expectFault(FaultCode::SensorTimeout);
    } else if (!std::strcmp(test, "tracking-invalid-start")) {
        badRange = true;
        reference();
        assert(requestStartTracking(2, now) == RequestResult::SensorInvalid);
        assert(pwm == 0 && isHomed());
    } else if (!std::strcmp(test, "sensor-io")) {
        startTrackedMove();
        busStall = true;
        tick(now + 100);
        assert(Wire.timeout == Config::WIRE_TIMEOUT_US && pwm == 0);
        assert(getLatestSensorSample().timedOut && !getLatestSensorSample().valid);
        busStall = false;
        measurementTimeout = true;
        tick(now + 100); tick(now + 50);
        assert(getLatestSensorSample().timedOut);
        measurementTimeout = false;
        tick(now + 100);
        assert(pwm == 0 && !hasFreshValidDistance(now));
        badRange = true;
        tick(now + 100);
        badRange = false;
        tick(now + 100); tick(now + 100);
        assert(pwm == 0 && !hasFreshValidDistance(now));
        tick(now + 100);
        assert(pwm == 0 && hasFreshValidDistance(now));
        for (unsigned i = 0; i < 8 && !pwm; ++i) {
            renewCommunication(now);
            tick(now + 100);
        }
        assert(pwm > 0 && hasFreshValidDistance(now));
    } else if (!std::strcmp(test, "cutoff")) {
        setEncoderPosition(-100);
        testBeginMove(-200, now);
        assert(pwm > 0);
        for (unsigned i = 1; i < Config::CONTROL_CUTOFF_MS; ++i) testMotorTimerTick();
        assert(pwm > 0);
        testMotorTimerTick();
        assert(pwm == 0);
        finishMotorStartBoost();
        assert(pwm == 0);
        tick(200);
        expectFault(FaultCode::ControlCutoff);
        int32_t value = 0;
        uint8_t flags = 0;
        assert(readDiagnostic(14, now, value, flags) && value > 0 && flags == 255);
        assert(clearFault() && !isHomed() && pwm == 0);
    } else if (!std::strcmp(test, "communication")) {
        communicationTimeout();
    } else if (!std::strcmp(test, "lost-home")) {
        assert(requestHoming(1, now) == RequestResult::Accepted);
        tick(50);
        setEncoderPosition(25);
        tick(100);
        tick(Config::COMMUNICATION_TIMEOUT_MS);
        expectFault(FaultCode::CommunicationTimeout);
    } else if (!std::strcmp(test, "stop-reset-survey")) {
        stopAndResetModes(false);
    } else if (!std::strcmp(test, "stop-reset-tracking")) {
        stopAndResetModes(true);
    } else if (!std::strcmp(test, "lost-survey")) {
        reference();
        assert(requestMoveRelative(2, -100, now) == RequestResult::Accepted);
        const uint32_t start = now;
        for (uint8_t index = 1; index <= 3; ++index)
        {
            setEncoderPosition(-5 * index);
            tick(start + index * 400);
            assert(pwm > 0);
        }
        tick(start + Config::COMMUNICATION_TIMEOUT_MS);
        expectFault(FaultCode::CommunicationTimeout);
    } else if (!std::strcmp(test, "lost-tracking")) {
        rangeMm = 10;
        reference();
        tick(now + 100); tick(now + 100); tick(now + 100);
        assert(requestStartTracking(2, now) == RequestResult::Accepted);
        tick(now + Config::COMMUNICATION_TIMEOUT_MS);
        expectFault(FaultCode::CommunicationTimeout);
    } else if (!std::strcmp(test, "encoder")) {
        setEncoderPosition(-100);
        testBeginMove(-200, now);
        setEncoderPosition(-10000);
        tick(5);
        expectFault(FaultCode::EncoderDiscontinuity);
        assert(clearFault());
        assert(encoderPositionCanStep(INT32_MAX, -1));
        assert(!encoderPositionCanStep(INT32_MIN, -1));
        encoderOverflow = !encoderPositionCanStep(INT32_MAX, 1);
        tick(10);
        expectFault(FaultCode::EncoderDiscontinuity);
    } else if (!std::strcmp(test, "settling") ||
               !std::strcmp(test, "stop-settling") ||
               !std::strcmp(test, "coast-fault") ||
               !std::strcmp(test, "settle-timeout") ||
               !std::strcmp(test, "lease-settling")) {
        testBeginMove(-100, now);
        assert(pwm > 0);
        setEncoderPosition(-95);
        tick(50);
        assert(pwm == 0 && getLifterState() == LifterState::Moving && tx.empty());
        assert(requestHoming(3, now) == RequestResult::Busy);
        if (!std::strcmp(test, "coast-fault")) {
            setEncoderPosition(-150);
            tick(75);
            expectFault(FaultCode::MoveSettling);
        } else if (!std::strcmp(test, "settle-timeout")) {
            for (unsigned i = 1; i <= 8; ++i) {
                setEncoderPosition(-95 - static_cast<long>(i));
                tick(50 + 50 * i);
            }
            expectFault(FaultCode::MoveSettling);
        } else if (!std::strcmp(test, "lease-settling")) {
            renewCommunication(now - 1480U);
            tick(70);
            expectFault(FaultCode::CommunicationTimeout);
        } else if (!std::strcmp(test, "stop-settling")) {
            requestStop();
            tick(170);
            assert(pwm == 0 && getLifterState() == LifterState::Idle && tx.empty());
        } else {
            setEncoderPosition(-117);
            tick(90);
            tick(169);
            assert(tx.empty() && pwm == 0);
            tick(170);
            const Packet complete = readResponse();
            assert(complete.command == static_cast<uint8_t>(Response::MoveComplete));
            assert(complete.value == -117 && pwm == 0 && getLifterState() == LifterState::Idle);
        }
    } else if (!std::strcmp(test, "bounds")) {
        setEncoderPosition(-Config::TRAVEL_MAX_COUNTS - 100);
        testBeginMove(Config::TRAVEL_MIN_COUNTS, now);
        setEncoderPosition(Config::TRAVEL_MIN_COUNTS - 1);
        tick(10);
        expectFault(FaultCode::TravelLimit);
    } else if (!std::strcmp(test, "rollover")) {
        now = UINT32_MAX - 300;
        setup();
        setEncoderPosition(-100);
        testBeginMove(-200, now);
        tick(now + 499);
        assert(pwm > 0);
        tick(now + 1);
        expectFault(FaultCode::MoveStall);
    } else if (!std::strcmp(test, "obstruction")) {
        reachCandidate();
        assert(pwm == 0 && !isHomed());
        setEncoderPosition(-294);
        assert(confirmHome(1, now) == RequestResult::InvalidState);
        expectFault(FaultCode::HomingZeroing);
    } else if (!std::strcmp(test, "home-timeout")) {
        assert(requestHoming(1, now) == RequestResult::Accepted);
        for (uint32_t elapsed = 300; elapsed < 12000; elapsed += 300) {
            renewCommunication(now);
            setEncoderPosition(elapsed / 2);
            tick(elapsed);
            assert(pwm > 0 && getLifterState() == LifterState::Homing && !isHomed());
        }
        tick(12000);
        expectFault(FaultCode::HomingSeekTimeout);
    } else if (!std::strcmp(test, "home-envelope")) {
        assert(requestHoming(1, now) == RequestResult::Accepted);
        setEncoderPosition(4500);
        tick(100);
        setEncoderPosition(9000);
        tick(200);
        expectFault(FaultCode::HomingSeekTimeout);
    } else if (!std::strcmp(test, "home-backoff-settle")) {
        assert(requestHoming(1, now) == RequestResult::Accepted);
        setEncoderPosition(30);
        tick(50); tick(550); tick(650);
        setEncoderPosition(-290);
        tick(750);
        assert(pwm == 0 && getLifterState() == LifterState::Homing);
        setEncoderPosition(-310);
        tick(850); tick(949);
        assert(getLifterState() == LifterState::Homing);
        tick(950);
        assert(getLifterState() == LifterState::HomeCandidate && !isHomed());
    } else if (!std::strcmp(test, "backoff")) {
        assert(requestHoming(1, now) == RequestResult::Accepted);
        setEncoderPosition(25);
        tick(50); tick(550); tick(650); tick(1150);
        expectFault(FaultCode::HomingBackoffNoMovement);
    } else if (!std::strcmp(test, "telemetry-off")) {
        queue(Command::EnableTelemetry, 1);
        tick(1);
        assert(readResponse().command == static_cast<uint8_t>(Response::Ack));
        tick(150);
        assert(readResponse().command == static_cast<uint8_t>(Response::Distance));
        assert(readResponse().command == static_cast<uint8_t>(Response::Encoder));
        assert(readResponse().command == static_cast<uint8_t>(Response::SensorDiagnostic));
        queue(Command::DisableTelemetry, 2);
        tick(160);
        assert(readResponse().command == static_cast<uint8_t>(Response::Ack));
        tick(500);
        assert(tx.empty() && pwm == 0);
    } else if (!std::strcmp(test, "crc-coverage")) {
        for (size_t index = 1; index <= 8; ++index) {
            for (uint8_t bit = 0; bit < 8; ++bit) {
                queue(Command::Home, 1);
                rx[index] ^= 1U << bit;
                tick(now + 10);
                const Packet reply = readResponse();
                assert(reply.command == static_cast<uint8_t>(Response::Nack));
                assert(reply.flags == static_cast<uint8_t>(NackReason::BadCrc));
                assert(pwm == 0 && getLifterState() == LifterState::Idle);
            }
        }
    } else if (!std::strcmp(test, "serial")) {
        queue(Command::Home, 100);
        rx[8] ^= 1;
        tick(1);
        assert(readResponse().flags == static_cast<uint8_t>(NackReason::BadCrc));
        rx.insert(rx.end(), {0x0A, 0x55, 0xAA, 0x0A});
        tick(2); tick(52);
        assert(getCommsCounter(0) == 1 && getCommsCounter(1) == 1);
        queue(Command::Home, 4);
        rx.back() = 0x44;
        queue(static_cast<Command>(0xFF), 2);
        tick(53);
        assert(!pwm && getCommsCounter(1) == 2);
        assert(readResponse().flags == static_cast<uint8_t>(NackReason::UnknownCommand));
        queue(Command::SetStandoff, 3, INT32_MIN);
        tick(54);
        assert(readResponse().flags == static_cast<uint8_t>(NackReason::OutOfRange));
        queue(Command::Home, 100);
        tick(55);
        assert(readResponse().command == static_cast<uint8_t>(Response::Ack) && pwm > 0);
        queue(Command::GetDiagnostic, 2, 6);
        tick(56);
        const Packet diagnostic = readResponse();
        assert(diagnostic.command == static_cast<uint8_t>(Response::Diagnostic) && diagnostic.value > 0);
        txSpace = 0;
        queue(Command::Stop, 3);
        tick(57);
        assert(pwm == 0 && getCommsCounter(2) > 0 && !isHomed());
        txSpace = 63;
        queue(Command::Home, 100); tick(58);
        assert(readResponse().flags == static_cast<uint8_t>(NackReason::Duplicate));
        queue(Command::Home, 99); tick(59);
        assert(readResponse().flags == static_cast<uint8_t>(NackReason::Duplicate));
        queue(Command::MoveAbsolute, 101, -25); tick(60);
        assert(readResponse().flags == static_cast<uint8_t>(NackReason::NotHomed));
        assert(pwm == 0 && !isHomed());
    } else if (!std::strcmp(test, "invalid-state")) {
        testSetLifterState(static_cast<LifterState>(0xFF));
        tick(1);
        expectFault(FaultCode::InvalidState);
    } else if (!std::strcmp(test, "fuzz")) {
        fuzz();
    } else {
        return 2;
    }
    std::puts(test);
}

bool consumeEncoderOverflow()
{
    const bool overflow = encoderOverflow;
    encoderOverflow = false;
    return overflow;
}
