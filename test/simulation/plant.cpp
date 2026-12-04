// Linux/host-only virtual mechanism. All command and control logic is linked from src/.
#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <fcntl.h>
#include <iostream>
#include <sstream>
#include <string>
#include <thread>
#include <unistd.h>

#include "Arduino.h"
#include "VL6180X.h"
#include "comms.hpp"
#include "config.hpp"
#include "encoder.hpp"
#include "distance_sensor.hpp"
#include "tracking.hpp"
#include "homing.hpp"
#include "motor_driver.hpp"
#include "state_machine.hpp"

void setup();
void loop();

namespace
{
    constexpr double upper = 0;
#ifdef LIFTER_LEGACY_PLANT
    constexpr double lower = -5400;
    constexpr double speedPerPwm = .004;
    constexpr double defaultCoastMs = 5;
    constexpr double defaultBreakaway = 110;
#else
    constexpr double lower = -7500;
    constexpr double speedPerPwm = .925 / 165;
    constexpr double defaultCoastMs = 22;
    constexpr double defaultBreakaway = 135;
#endif
    constexpr double countsPerMillimetre = Config::LIFTER_ENCODER_SCALE;
    struct Plant {
        double position = -700;
        double velocity = 0;
        double motionScale = 1;
        double negativeScale = 1;
        double accelerationMs = 12;
        double coastMs = defaultCoastMs;
        double minimumPwm = 110;
        double coastFloor = .008; // Passive friction arrests a nearly stationary carriage.
        double breakawayPwm = defaultBreakaway;
        double backlash = 0, slack = 0;
        int engagedDirection = 0;
        double biasMm = 0, noiseMm = 0, latencyMs = 18;
        uint32_t noiseSeed = 0x6180;
        long encoderJump = 0;
        bool frozenRange = false;
        double encoderOrigin = 0;
        double surfaceOffset = 10;
        double obstruction = 1; // Above the upper stop means absent.
        bool stalled = false, encoderFailed = false, reversed = false, driveReversed = false;
        bool sensorFailed = false, missing = false, busFailed = false;
        long frozenEncoder = 0;
        int a = 0, b = 0, pwm = 0;

        long encoder() const
        {
            if (encoderFailed) return frozenEncoder;
            const long count = std::lround(position - encoderOrigin) + encoderJump;
            return reversed ? -count : count;
        }

        void tick()
        {
            const int direction = driveReversed ? a - b : b - a;
            const double threshold = std::abs(velocity) < .01
                ? std::max(minimumPwm, breakawayPwm) : minimumPwm;
            const double target = stalled || pwm < threshold ? 0
                : direction * pwm * speedPerPwm * motionScale * (direction < 0 ? negativeScale : 1);
            velocity += (target - velocity) / (target ? accelerationMs : coastMs);
            if (stalled || (!pwm && std::abs(velocity) < coastFloor)) velocity = 0;
            const double end = obstruction < upper && position <= obstruction ? obstruction : upper;
            double displacement = velocity;
            const int motionDirection = velocity > 0 ? 1 : -1;
            if (std::abs(velocity) > .01 && motionDirection != engagedDirection)
            {
                slack = engagedDirection ? backlash : 0;
                engagedDirection = motionDirection;
            }
            const double takenUp = std::min(slack, std::abs(displacement));
            slack -= takenUp;
            displacement -= motionDirection * takenUp;
            position += displacement;
            if (position < lower || position > end)
            {
                position = std::max(lower, std::min(end, position));
                velocity = 0;
            }
        }

        int distance(double noise = 0) const
        {
            return static_cast<int>(std::lround(surfaceOffset + biasMm + noise +
                (position + Config::HOME_BACKOFF_COUNTS) / countsPerMillimetre));
        }

        double sampleNoise()
        {
            double sum = 0;
            for (int i = 0; i < 3; ++i)
            {
                noiseSeed = noiseSeed * 1664525U + 1013904223U;
                sum += 2.0 * (noiseSeed >> 16) / 65535.0 - 1.0;
            }
            return sum * noiseMm;
        }
    } plant;

    uint32_t clockMs = 0;
    unsigned pausedTicks = 0;
    double playback = 1;
    bool marked = false, motorAtMark = false;
    uint32_t markedAt = 0;
    long markedEncoder = 0;
    double markedPosition = 0, physicalDisplacementAtDisable = 0;
    int64_t disabledAfter = -1;
    long displacementAtDisable = 0;
    unsigned observedTransitions = 0, unexpectedTransitions = 0, unexpectedEnables = 0;
    LifterState previousState = LifterState::Idle;

    bool allowedTransition(LifterState from, LifterState to)
    {
        if (to == LifterState::Fault || to == LifterState::Idle) return true;
        if (from == LifterState::Idle)
            return to == LifterState::Homing || to == LifterState::Moving || to == LifterState::Tracking;
        return from == LifterState::Homing && static_cast<int>(to) == 6; // Protocol 2 HOME candidate.
    }
    std::deque<uint8_t> rx, tx;
    unsigned wireBytes = 0;
    bool ready = false;
    uint32_t conversionStart = 0;
    int conversion = 0, rangeStatus = 0;
}

SerialPort Serial;
WirePort Wire;
unsigned long millis() { return clockMs; }
void pinMode(uint8_t, int) {}
void digitalWrite(uint8_t pin, int value)
{
    if (pin == Config::MOTOR_A) plant.a = value;
    if (pin == Config::MOTOR_B) plant.b = value;
}
void analogWrite(uint8_t pin, int value) { if (pin == Config::MOTOR_EN) plant.pwm = value; }
void initialiseEncoder() { plant.encoderOrigin = plant.position; plant.encoderJump = 0; }
long getEncoderPosition() { return plant.encoder(); }
void setEncoderPosition(long position)
{
    plant.encoderOrigin = plant.position + plant.encoderJump - (plant.reversed ? -position : position);
}
bool consumeEncoderOverflow() { return false; }
bool zeroEncoderIfAt(long expected)
{
    if (plant.encoder() != expected) return false;
    setEncoderPosition(0);
    return true;
}
void SerialPort::begin(unsigned long) {}
int SerialPort::available() { return rx.size(); }
int SerialPort::read() { const int value = rx.front(); rx.pop_front(); return value; }
int SerialPort::availableForWrite() { return 63 - tx.size(); }
size_t SerialPort::write(const uint8_t* bytes, size_t count)
{
    tx.insert(tx.end(), bytes, bytes + count);
    return count;
}

void VL6180X::configureDefault() { last_status = plant.busFailed ? 5 : 0; }
#ifdef BASELINE_FIRMWARE
uint8_t VL6180X::readReg(uint16_t) { return plant.missing ? 0xFF : 0xB4; }
uint16_t VL6180X::readRangeSingleMillimeters()
{
    return std::max(0, std::min(255, plant.distance()));
}
uint8_t VL6180X::readRangeStatus()
{
    return plant.sensorFailed || plant.distance() < 1 || plant.distance() > 100 ? 7 : 0;
}
bool VL6180X::timeoutOccurred() { return plant.busFailed; }
#endif
void WirePort::beginTransmission(uint8_t) { wireBytes = 0; }
size_t WirePort::write(uint8_t value) { if (++wireBytes == 2) reg = value; return 1; }
uint8_t WirePort::endTransmission()
{
    if (plant.busFailed) { timedOut = true; return 5; }
    if (plant.missing) return 2;
    if (wireBytes == 3 && reg == VL6180X::SYSRANGE__START)
    {
        conversionStart = clockMs;
        if (!plant.frozenRange) conversion = plant.distance(plant.sampleNoise());
        rangeStatus = plant.sensorFailed || conversion < 1 || conversion > 100 ? 7 : 0;
        ready = true;
    }
    if (wireBytes == 3 && reg == VL6180X::SYSTEM__INTERRUPT_CLEAR) ready = false;
    return 0;
}
uint8_t WirePort::requestFrom(uint8_t, uint8_t count) { return count; }
int WirePort::read()
{
    switch (reg)
    {
        case VL6180X::IDENTIFICATION__MODEL_ID: return 0xB4;
        case VL6180X::SYSTEM__INTERRUPT_CONFIG_GPIO: return 0x24;
        case VL6180X::RESULT__INTERRUPT_STATUS_GPIO:
            return ready && clockMs - conversionStart >= plant.latencyMs ? 4 : 0;
        case VL6180X::RESULT__RANGE_STATUS: return rangeStatus << 4;
        case VL6180X::RESULT__RANGE_VAL: return std::max(0, std::min(255, conversion));
        default: return -1;
    }
}

namespace
{
    void advance()
    {
        ++clockMs;
#ifndef BASELINE_FIRMWARE
        testMotorTimerTick();
#endif
        plant.tick();
        if (pausedTicks) --pausedTicks;
        else loop();
        const auto state = getLifterState();
        if (state != previousState)
        {
            ++observedTransitions;
            if (!allowedTransition(previousState, state)) ++unexpectedTransitions;
        }
        previousState = state;
        if (plant.pwm && state != LifterState::Homing && state != LifterState::Moving &&
            state != LifterState::Tracking) ++unexpectedEnables;
        if (marked && motorAtMark && !plant.pwm && disabledAfter < 0)
        {
            disabledAfter = static_cast<uint32_t>(clockMs - markedAt);
            displacementAtDisable = plant.encoder() - markedEncoder;
            physicalDisplacementAtDisable = plant.position - markedPosition;
        }
    }

    double bounded(double value, double minimum, double maximum)
    {
        return std::max(minimum, std::min(maximum, value));
    }

    bool control(const std::string& line)
    {
        std::istringstream input(line);
        std::string action;
        double value = 0;
        input >> action >> value;
        if (action == "quit") return false;
        if (action == "playback") playback = std::max(0., std::min(3., value));
        if (action == "clock") clockMs = static_cast<uint32_t>(
            std::max(0., std::min(static_cast<double>(UINT32_MAX), value)));
        if (action == "mark" || action == "stall" || action == "encoder" ||
            action == "sensor" || action == "bus" || action == "reverse" ||
            action == "reverse-drive" || action == "obstruction" || action == "pause")
        {
            marked = true;
            motorAtMark = plant.pwm != 0;
            markedAt = clockMs;
            markedEncoder = plant.encoder();
            markedPosition = plant.position;
            physicalDisplacementAtDisable = 0;
            disabledAfter = -1;
            displacementAtDisable = 0;
        }
        if (action == "inspect")
        {
            const auto& sample = getLatestSensorSample();
            int32_t target = 0, elapsed = 0;
            uint8_t flags = 0;
#ifndef BASELINE_FIRMWARE
            readDiagnostic(3, clockMs, target, flags);
            readDiagnostic(5, clockMs, elapsed, flags);
#else
            (void)flags;
#endif
            std::cout << "inspect " << clockMs << ' ' << plant.position << ' ' << plant.velocity
                      << ' ' << plant.encoder() << ' ' << plant.pwm << ' ' << plant.b - plant.a
                      << ' ' << sample.distanceMm << ' ' << sample.valid << ' ' << sample.timedOut
                      << ' ' << static_cast<int>(getLifterState()) << ' ' << isHomed()
                      << ' ' << static_cast<int>(getFaultCode()) << ' ' << plant.obstruction
                      << ' ' << target << ' ' << plant.encoderOrigin << ' ' << (plant.reversed ? -1 : 1)
                      << ' ' << getTrackingStandoff() << ' ' << elapsed
                      << ' ' << disabledAfter << ' ' << displacementAtDisable << ' ' << physicalDisplacementAtDisable
                      << ' ' << observedTransitions << ' ' << unexpectedTransitions << ' ' << unexpectedEnables
                      << ' ' << lower << ' ' << upper << ' ' << Wire.timeout
                      << ' ' << Config::HOME_SEEK_TIMEOUT_MS << ' ' << Config::MOVE_TIMEOUT_MS
                      << ' ' << Config::SENSOR_TIMEOUT_MS << ' ' << Config::MOVE_STALL_TIME_MS
                      << ' ' << Config::HOME_BACKOFF_TIMEOUT_MS
#ifndef BASELINE_FIRMWARE
                      << ' ' << Config::COMMUNICATION_TIMEOUT_MS << ' ' << int(Config::CONTROL_CUTOFF_MS)
#else
                      << " -1 -1"
#endif
                      << std::endl;
            return true;
        }
        if (action == "reset") { rx.clear(); tx.clear(); ready = false; pausedTicks = 0; setup(); }
        else if (action == "pause")
            pausedTicks = static_cast<unsigned>(std::max(0.0, std::min(5000.0, value)));
        else if (action == "stall") plant.stalled = value != 0;
        else if (action == "obstruction") plant.obstruction = value;
        else if (action == "sensor") plant.sensorFailed = value != 0;
        else if (action == "missing") plant.missing = value != 0;
        else if (action == "bus") plant.busFailed = value != 0;
        else if (action == "reverse") plant.reversed = value != 0;
        else if (action == "reverse-drive") plant.driveReversed = value != 0;
        else if (action == "position")
        {
            plant.position = std::max(lower, std::min(upper, value));
            plant.velocity = 0;
        }
        else if (action == "encoder")
        {
            plant.frozenEncoder = plant.encoder();
            plant.encoderFailed = value != 0;
        }
        else if (action == "encoder-jump") plant.encoderJump = bounded(value, -1e6, 1e6);
        else if (action == "coast") plant.coastMs = bounded(value, 1., 300.);
        else if (action == "coast-floor") plant.coastFloor = bounded(value, 0., .1);
        else if (action == "accel") plant.accelerationMs = bounded(value, 1., 300.);
        else if (action == "breakaway") plant.breakawayPwm = bounded(value, 0., 255.);
        else if (action == "minimum-pwm") plant.minimumPwm = bounded(value, 0., 255.);
        else if (action == "backlash") plant.backlash = bounded(value, 0., 200.);
        else if (action == "negative-scale") plant.negativeScale = bounded(value, .1, 2.);
        else if (action == "bias") plant.biasMm = bounded(value, -100., 100.);
        else if (action == "noise") plant.noiseMm = bounded(value, 0., 20.);
        else if (action == "latency") plant.latencyMs = bounded(value, 0., 1000.);
        else if (action == "freeze-range") plant.frozenRange = value != 0;
        else if (action == "surface") plant.surfaceOffset = value;
        else if (action == "pace") plant.motionScale = std::max(0., std::min(1., value));
        std::cout << "plant " << clockMs << ' ' << plant.position << ' ' << plant.velocity
                  << ' ' << plant.encoder() << ' ' << plant.pwm << ' ' << plant.distance()
                  << ' ' << static_cast<int>(getLifterState()) << ' ' << isHomed() << std::endl;
        return true;
    }

    void readUart(int master)
    {
        uint8_t bytes[128];
        const ssize_t count = read(master, bytes, sizeof(bytes));
        for (ssize_t index = 0; index < count && rx.size() < 63; ++index)
            rx.push_back(bytes[index]);
    }

    void writeUart(int master)
    {
        uint8_t bytes[63];
        const size_t count = std::min(tx.size(), sizeof(bytes));
        std::copy_n(tx.begin(), count, bytes);
        if (count == 0) return;
        const ssize_t sent = write(master, bytes, count);
        if (sent > 0) tx.erase(tx.begin(), tx.begin() + sent);
        else if (sent < 0 && errno == EIO) tx.clear();
    }
}

#ifndef BASELINE_FIRMWARE
namespace
{
    struct Experiment {
        uint32_t seed = 0x4c494654;
        unsigned cycle = 0;
        uint8_t sequence = 0;
        uint8_t pingId = 254;
        uint32_t lastPing = 0;
        std::deque<std::string> history;
        std::deque<Packet> responses;
        unsigned poweredHoming = 0, poweredMoving = 0, poweredTracking = 0, quietMoving = 0;

        void log(const std::string& event)
        {
            if (history.size() == 32) history.pop_front();
            history.push_back(std::to_string(clockMs) + " " + event);
        }

        void require(bool condition, const char* evidence)
        {
            if (condition) return;
            std::cerr << "seed=0x4c494654 cycle=" << cycle << " ms=" << clockMs
                      << " state=" << static_cast<int>(getLifterState())
                      << " fault=" << static_cast<int>(getFaultCode())
                      << " encoder=" << plant.encoder() << " pwm=" << plant.pwm
                      << " distance=" << plant.distance() << ": " << evidence << '\n';
            for (const auto& event : history) std::cerr << event << '\n';
            std::exit(1);
        }

        void send(Command command, uint8_t id, int32_t value = 0)
        {
            uint8_t frame[Protocol::PacketLength];
            Protocol::encode(Packet(static_cast<uint8_t>(command), id, value, 0), frame);
            rx.insert(rx.end(), frame, frame + sizeof(frame));
            if (command != Command::Ping)
                log("command " + std::to_string(static_cast<uint8_t>(command)) +
                    " sequence " + std::to_string(id) + " value " + std::to_string(value));
        }

        void tick()
        {
            const bool sendingPing = clockMs - lastPing >= 300 && rx.empty();
            if (sendingPing)
            {
                lastPing = clockMs;
                pingId = sequence == 254 ? 253 : 254;
                send(Command::Ping, pingId);
            }
            advance();
            const auto state = getLifterState();
            poweredHoming += plant.pwm && state == LifterState::Homing;
            poweredMoving += plant.pwm && state == LifterState::Moving;
            poweredTracking += plant.pwm && state == LifterState::Tracking;
            quietMoving += !plant.pwm && state == LifterState::Moving;
            while (tx.size() >= Protocol::PacketLength)
            {
                uint8_t frame[Protocol::PacketLength];
                for (auto& byte : frame) { byte = tx.front(); tx.pop_front(); }
                Packet packet;
                require(Protocol::decode(frame, packet) == Protocol::DecodeStatus::Valid, "bad TX");
                if (!sendingPing || packet.sequence != pingId || packet.command != static_cast<uint8_t>(Response::Ack))
                    responses.push_back(packet);
                if (responses.size() > 32) responses.pop_front();
            }
        }

        Packet expect(Response type, uint8_t id, unsigned limit)
        {
            for (unsigned elapsed = 0; elapsed <= limit; ++elapsed)
            {
                for (auto it = responses.begin(); it != responses.end(); ++it)
                {
                    if (it->command == static_cast<uint8_t>(type) && it->sequence == id)
                    {
                        const Packet packet = *it;
                        responses.erase(it);
                        return packet;
                    }
                    if (type != Response::Fault && it->command == static_cast<uint8_t>(Response::Fault))
                        require(false, "unexpected fault frame");
                    if (type != Response::Nack && it->sequence == id && it->command == static_cast<uint8_t>(Response::Nack))
                        require(false, "command rejected");
                }
                tick();
            }
            require(false, "expected event not received");
            return Packet();
        }

        void wait(unsigned duration)
        {
            for (unsigned i = 0; i < duration; ++i) tick();
        }

        void move(int target)
        {
            const uint8_t id = ++sequence;
            send(Command::MoveAbsolute, id, target);
            expect(Response::Ack, id, 20);
            const Packet complete = expect(Response::MoveComplete, id, 5000);
            require(std::abs(complete.value - target) <= 30, "move target");
            wait(40);
            require(!plant.pwm && isHomed() && getLifterState() == LifterState::Idle, "move did not settle");
            require(std::abs(plant.encoder() - complete.value) <= 1, "coast outside tolerance");
        }

        void homingSweep()
        {
            struct Case { double start, pace, obstruction; uint8_t fault; };
            const Case cases[] = {
                {-5, 1, 1, 2}, {-40, 1, 1, 0}, {-700, 1, 1, 0},
                {-3700, 1, 1, 0}, {-7490, 1, 1, 0}, {-7490, .75, 1, 0},
                {-7490, .60, 1, 4}, {-1200, 1, -450, 0},
            };
            for (const auto& scenario : cases)
            {
                plant = Plant();
                plant.position = scenario.start;
                plant.motionScale = scenario.pace;
                plant.obstruction = scenario.obstruction;
                setup();
                responses.clear();
                const uint8_t id = ++sequence;
                const uint32_t started = clockMs;
                send(Command::Home, id);
                expect(Response::Ack, id, 20);
                if (scenario.fault)
                    require(expect(Response::Fault, id, 12100).flags == scenario.fault, "wrong homing fault");
                else
                {
                    expect(Response::HomeCandidate, id, 13000);
                    const double stop = std::min(0.0, scenario.obstruction);
                    require(plant.position <= stop - 315 && plant.position >= stop - 355,
                            "backoff exceeded model acceptance band");
                    if (scenario.obstruction > 0)
                    {
                        send(Command::ConfirmHome, id + 1);
                        expect(Response::Nack, id + 1, 20);
                        require(!isHomed(), "wrong confirmation homed");
                        send(Command::ConfirmHome, id);
                        expect(Response::HomeComplete, id, 20);
                        require(isHomed() && plant.encoder() == 0, "confirmation failed");
                    }
                }
                require(!plant.pwm, "homing output remained enabled");
                if (scenario.fault || scenario.obstruction < 0)
                    require(!isHomed(), "implicit homing");
                std::cout << "Homing sweep: start " << scenario.start << ", pace " << scenario.pace
                          << ", obstruction " << scenario.obstruction << ", fault " << int(scenario.fault)
                          << ", duration " << clockMs - started << " ms\n";
            }
        }

        void adverseTracking()
        {
            plant.surfaceOffset = 16;
            plant.biasMm = 1;
            plant.noiseMm = 0.8;
            plant.latencyMs = 40;
            plant.backlash = 20;
            plant.negativeScale = .85;
            setup();
            send(Command::Home, 1);
            expect(Response::HomeCandidate, 1, 3000);
            send(Command::ConfirmHome, 1);
            expect(Response::HomeComplete, 1, 20);
            wait(600);
            // An apparently valid but unresponsive stream cannot be identified by freshness.
            plant.frozenRange = true;
            send(Command::StartTracking, 2);
            expect(Response::Ack, 2, 20);
            require(expect(Response::Fault, 2, 9000).flags == 0x32, "wrong non-convergence fault");
            require(poweredTracking > 500 && !plant.pwm && !isHomed(),
                    "frozen range did not exercise powered tracking and fault");
            std::cout << "Frozen range: bounded non-convergence after " << poweredTracking
                      << " powered ticks\n";
        }

        void run(unsigned cycles, bool progress)
        {
            clockMs = UINT32_MAX - 4000;
            const uint32_t start = clockMs;
            lastPing = clockMs;
            setup();
            for (cycle = 0; cycle < cycles; ++cycle)
            {
                responses.clear();
                seed ^= seed << 13; seed ^= seed >> 17; seed ^= seed << 5;
                plant.motionScale = .85 + (seed % 16) * .01;
                plant.coastMs = 15 + (seed >> 4) % 14;
                plant.backlash = (seed >> 8) % 18;
                plant.negativeScale = .9 + ((seed >> 12) % 21) * .01;
                plant.noiseMm = .15 + ((seed >> 18) % 7) * .05;
                plant.latencyMs = 10 + (seed >> 22) % 25;
                const uint8_t home = ++sequence;
                send(Command::Home, home);
                expect(Response::Ack, home, 20);
                expect(Response::HomeCandidate, home, 7500);
                require(!plant.pwm && !isHomed() && plant.position < -300, "candidate invariant");
                send(Command::ConfirmHome, home);
                expect(Response::HomeComplete, home, 20);
                expect(Response::Ack, home, 20);
                move(-100 - seed % 100);
                move(-25);
                plant.surfaceOffset = 16;
                wait(400);
                const uint8_t track = ++sequence;
                send(Command::StartTracking, track);
                expect(Response::Ack, track, 20);
                send(Command::GetDiagnostic, 248, 18);
                const Packet ordering = expect(Response::Diagnostic, 248, 20);
                require(ordering.flags == 1 && ordering.value == track, "tracking sequence not committed");
                wait(6500);
                require(getLifterState() == LifterState::Tracking && !plant.pwm &&
                        std::abs(plant.distance() - 10) <= 3,
                        "tracking did not converge");
                if (cycle % 7 == 0)
                {
                    log("inject range loss then recover");
                    plant.sensorFailed = true;
                    require(expect(Response::Fault, track, 1500).flags ==
                            static_cast<uint8_t>(FaultCode::SensorTimeout), "wrong injected fault");
                    require(!plant.pwm && !isHomed(), "fault did not inhibit drive");
                    plant.sensorFailed = false;
                    wait(500);
                    send(Command::ClearFault, 249);
                    expect(Response::Ack, 249, 20);
                    require(!isHomed() && !plant.pwm, "recovery resumed motion");
                }
                else
                {
                    send(Command::Stop, 249);
                    expect(Response::Ack, 249, 20);
                }
                require(getLifterState() == LifterState::Idle, "cycle did not return to Idle");
                if (progress && (cycle + 1) % 250 == 0)
                    std::cout << cycle + 1 << "/" << cycles
                              << " · Idle, drive off · encoder " << plant.encoder()
                              << " · virtual elapsed " << clockMs - start << " ms · "
                              << unexpectedEnables << " unexpected enable ticks · "
                              << unexpectedTransitions << " disallowed transitions" << std::endl;
            }
            require(poweredHoming && poweredMoving && poweredTracking && quietMoving,
                    "powered states and quiet movement did not all run");
            std::cout << "Powered ticks (homing/moving/tracking): " << poweredHoming << '/'
                      << poweredMoving << '/' << poweredTracking << "; moving without PWM: "
                      << quietMoving << " ticks\n";
            require(!unexpectedEnables && !unexpectedTransitions, "plant state/output invariant failed");
            int32_t faults = 0;
            uint8_t flags = 0;
            require(readDiagnostic(8, clockMs, faults, flags) &&
                    faults == static_cast<int32_t>((cycles + 6) / 7), "fault counter mismatch");
            uint8_t invalid[Protocol::PacketLength];
            Protocol::encode(Packet(static_cast<uint8_t>(Command::Ping), 21, 0, 0), invalid);
            invalid[8] ^= 1;
            for (unsigned count = 0; count < 65540; ++count)
            {
                rx.insert(rx.end(), invalid, invalid + sizeof(invalid));
                tick();
            }
            require(getCommsCounter(0) == UINT16_MAX && !plant.pwm, "CRC counter did not saturate");
            std::cout << cycles << " complete cycles, " << faults
                      << " injected and recovered sensor faults; elapsed=" << clockMs - start
                      << " virtual ms; seed=0x4c494654; CRC counter saturated\n";
        }
    };
}
#endif

int main(int argc, char** argv)
{
#ifndef BASELINE_FIRMWARE
    if (argc == 2 && std::strcmp(argv[1], "--homing-sweep") == 0)
    {
        Experiment().homingSweep();
        return 0;
    }
    if (argc == 2 && std::strcmp(argv[1], "--adverse-tracking") == 0)
    {
        Experiment().adverseTracking();
        return 0;
    }
    if ((argc == 3 || argc == 4) && std::strcmp(argv[1], "--cycles") == 0)
    {
        if (argc == 4 && std::strcmp(argv[3], "--progress") != 0) return 2;
        Experiment().run(std::stoul(argv[2]), argc == 4);
        return 0;
    }
#endif
    playback = argc == 2 ? std::strtod(argv[1], nullptr) : 1.0;
    if (!(playback >= 0.1 && playback <= 3.0)) return 2;
    const int master = posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (master < 0 || grantpt(master) || unlockpt(master) || !ptsname(master))
    {
        std::perror("pseudo-terminal");
        return 2;
    }
    if (fcntl(STDIN_FILENO, F_SETFL, O_NONBLOCK) < 0) return 2;
    setup();
    std::cout << ptsname(master) << std::endl;
    std::string pending;
    auto last = std::chrono::steady_clock::now();
    double available = 0;
    bool running = true;
    while (running)
    {
        char input[256];
        const ssize_t count = read(STDIN_FILENO, input, sizeof(input));
        if (count == 0) break;
        if (count > 0) pending.append(input, count);
        size_t end;
        while ((end = pending.find('\n')) != std::string::npos)
        {
            running = control(pending.substr(0, end));
            pending.erase(0, end + 1);
            if (!running) break;
        }
        readUart(master);
        const auto now = std::chrono::steady_clock::now();
        available += std::chrono::duration<double, std::milli>(now - last).count() * playback;
        last = now;
        while (available >= 1.0)
        {
            advance();
            writeUart(master);
            available -= 1.0;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    close(master);
}
