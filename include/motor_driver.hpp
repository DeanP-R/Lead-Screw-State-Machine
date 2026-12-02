#pragma once

#include <Arduino.h>

enum class MotorDirection : int8_t { Negative = -1, Stopped = 0, Positive = 1 };

void initialiseMotor();
void commandMotor(MotorDirection direction, uint8_t runPwm, unsigned long now);
void updateMotor(unsigned long now);
void finishMotorStartBoost();
void stopMotor();
bool isMotorRunning();
MotorDirection getMotorDirection();
uint8_t getAppliedPwm();
unsigned long getMotorCommandStartTime();

// Timer 2 enforces this lease while interrupts are running.
void serviceMotorControl();
bool consumeMotorCutoff();
#ifdef UNIT_TEST
void testMotorTimerTick();
#endif
