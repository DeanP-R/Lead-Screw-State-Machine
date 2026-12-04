#include "motor_driver.hpp"
#include "config.hpp"

#ifdef __AVR__
#include <avr/interrupt.h>
#include <util/atomic.h>
#endif

namespace
{
    MotorDirection direction = MotorDirection::Stopped;
    uint8_t requestedPwm = 0;
    uint8_t appliedPwm = 0;
    unsigned long commandStart = 0;
    unsigned long commandTimeout = Config::MOTOR_COMMAND_TIMEOUT_MS;
    unsigned long lastRamp = 0;

    volatile uint8_t controlBudget = 0;
    volatile bool cutoff = false;

    void timerTick()
    {
        if (controlBudget == 0 || --controlBudget != 0) return;
        cutoff = true;
#ifdef __AVR__
        PORTB &= ~_BV(PORTB1);
        TCCR1A &= ~(_BV(COM1A1) | _BV(COM1A0));
#else
        analogWrite(Config::MOTOR_EN, 0);
#endif
    }

    void applyPwm()
    {
#ifdef __AVR__
        ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
#endif
        {
            if (!cutoff)
            {
                if (!controlBudget) controlBudget = Config::CONTROL_CUTOFF_MS;
                analogWrite(Config::MOTOR_EN, appliedPwm);
            }
        }
    }

    void applyDirection(MotorDirection requested)
    {
        if (requested == MotorDirection::Positive)
        {
            digitalWrite(Config::MOTOR_A, LOW);
            digitalWrite(Config::MOTOR_B, HIGH);
        }
        else if (requested == MotorDirection::Negative)
        {
            digitalWrite(Config::MOTOR_A, HIGH);
            digitalWrite(Config::MOTOR_B, LOW);
        }
        else
        {
            digitalWrite(Config::MOTOR_A, LOW);
            digitalWrite(Config::MOTOR_B, LOW);
        }
    }
}

void initialiseMotor()
{
    // EN is driven low before either direction pin can energise the bridge.
    digitalWrite(Config::MOTOR_EN, LOW);
    pinMode(Config::MOTOR_EN, OUTPUT);
    digitalWrite(Config::MOTOR_A, LOW);
    digitalWrite(Config::MOTOR_B, LOW);
    pinMode(Config::MOTOR_A, OUTPUT);
    pinMode(Config::MOTOR_B, OUTPUT);
    stopMotor();
    cutoff = false;
#ifdef __AVR__
    static_assert(Config::MOTOR_EN == 9 && F_CPU == 16000000UL,
                  "Timer cutoff requires Nano D9/OC1A and 16 MHz");
    // Timer 2 CTC, 1 kHz. This firmware reserves Timer 2 exclusively.
    TCCR2B = 0;
    TCCR2A = _BV(WGM21);
    TCNT2 = 0;
    OCR2A = 249;
    TIFR2 = _BV(OCF2A);
    TIMSK2 = _BV(OCIE2A);
    TCCR2B = _BV(CS22);
#endif
}

void commandMotor(MotorDirection requested, uint8_t runPwm, unsigned long now, unsigned long timeout)
{
    if (requested == MotorDirection::Stopped) { stopMotor(); return; }
    if (runPwm < Config::MOTOR_MIN_PWM) runPwm = Config::MOTOR_MIN_PWM;

    if (direction != requested || direction == MotorDirection::Stopped)
    {
        analogWrite(Config::MOTOR_EN, 0);
        applyDirection(requested);
        direction = requested;
        commandStart = now;
        commandTimeout = timeout;
        lastRamp = now;
        appliedPwm = Config::MOTOR_START_PWM;
    }
    requestedPwm = runPwm;
    applyPwm();
}

void updateMotor(unsigned long now)
{
    if (direction == MotorDirection::Stopped) return;
    if (static_cast<uint32_t>(now - commandStart) >= commandTimeout)
    {
        stopMotor();
        return;
    }
    if (static_cast<uint32_t>(now - commandStart) < Config::MOTOR_START_BOOST_MS) return;
    if (static_cast<uint32_t>(now - lastRamp) < Config::MOTOR_RAMP_INTERVAL_MS) return;
    lastRamp = now;
    if (appliedPwm > requestedPwm)
    {
        const uint8_t difference = appliedPwm - requestedPwm;
        appliedPwm -= difference > Config::MOTOR_RAMP_STEP
            ? Config::MOTOR_RAMP_STEP : difference;
    }
    else if (appliedPwm < requestedPwm)
    {
        const uint8_t difference = requestedPwm - appliedPwm;
        appliedPwm += difference > Config::MOTOR_RAMP_STEP
            ? Config::MOTOR_RAMP_STEP : difference;
    }
    applyPwm();
}

void finishMotorStartBoost()
{
    if (direction == MotorDirection::Stopped) return;
    appliedPwm = requestedPwm;
    applyPwm();
}

void stopMotor()
{
    controlBudget = 0;
    analogWrite(Config::MOTOR_EN, 0);
    applyDirection(MotorDirection::Stopped);
    direction = MotorDirection::Stopped;
    requestedPwm = 0;
    appliedPwm = 0;
}

bool isMotorRunning() { return direction != MotorDirection::Stopped; }
MotorDirection getMotorDirection() { return direction; }
uint8_t getAppliedPwm() { return appliedPwm; }
unsigned long getMotorCommandStartTime() { return commandStart; }

void serviceMotorControl()
{
#ifdef __AVR__
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
#endif
    {
        if (controlBudget != 0 && !cutoff) controlBudget = Config::CONTROL_CUTOFF_MS;
    }
}

bool consumeMotorCutoff()
{
    if (!cutoff) return false;
    // The ISR already disconnected PWM. Keep the requested output for the fault snapshot.
    cutoff = false;
    return true;
}

#ifdef __AVR__
ISR(TIMER2_COMPA_vect) { timerTick(); }
#elif defined(UNIT_TEST)
void testMotorTimerTick() { timerTick(); }
#endif
