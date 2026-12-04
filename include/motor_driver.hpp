#pragma once

#include <Arduino.h>
#include "config.hpp"

enum class MotorDirection : int8_t { Negative = -1, Stopped = 0, Positive = 1 };

void initialiseMotor();
void commandMotor(MotorDirection direction, uint8_t runPwm, unsigned long now,
                  unsigned long timeout = Config::MOTOR_COMMAND_TIMEOUT_MS);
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
