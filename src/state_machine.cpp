#include "state_machine.hpp"

#include "comms.hpp"
#include "config.hpp"
#include "control_logic.hpp"
#include "distance_sensor.hpp"
#include "encoder.hpp"
#include "homing.hpp"
#include "motor_driver.hpp"
#include "tracking.hpp"

#include <limits.h>

namespace
{
    LifterState state = LifterState::Idle;
    FaultCode fault = FaultCode::None;
    bool telemetryEnabled = false;
    uint8_t telemetrySequence = 0;
    uint8_t operationSequence = 0;
    unsigned long lastTelemetry = 0;
    unsigned long operationStart = 0;
    unsigned long lastProgressTime = 0;
    unsigned long trackingSettledFrom = 0;
    bool trackingSettling = false;
    bool trackingHolding = false;
    uint8_t postMoveSamples = 0;
    bool trackingMoveAborted = false;
    unsigned long lastTrackingSample = 0;
    long moveTarget = 0;
    long lastProgressPosition = 0;
    bool trackingMove = false;
    bool moveSettling = false;
    unsigned long outputDisabledAt = 0;
    long cutoffPosition = 0;
    enum class MotionMode : uint8_t { Normal, CommissioningJog, TravelSurvey };
    MotionMode motionMode = MotionMode::Normal;
    unsigned long lastCommunication = 0;
    unsigned long lastUsableDistance = 0;
    long observedPosition = 0;
    int32_t recentDisplacement = 0;
    uint8_t operationCommand = 0;
    LifterState previousState = LifterState::Idle;
    uint16_t transitions = 0;
    uint16_t faultOccurrences = 0;

    struct FaultSnapshot
    {
        int32_t position, displacement, target, sensorAge, elapsed;
        uint8_t code, state, command, sequence, output, pwm, flags;
    };
    FaultSnapshot snapshot = {};

    int32_t boundedInt32(int64_t value)
    {
        if (value > INT32_MAX) return INT32_MAX;
        if (value < INT32_MIN) return INT32_MIN;
        return static_cast<int32_t>(value);
    }

    void enterState(LifterState next)
    {
        if (next == state) return;
        previousState = state;
        state = next;
        if (transitions != UINT16_MAX) ++transitions;
    }

    int32_t sampleAge(unsigned long now)
    {
        const SensorSample& sample = getLatestSensorSample();
        if (sample.rangeStatus == 0xFF && !sample.timedOut) return -1;
        return boundedInt32(static_cast<uint32_t>(now - sample.timestamp));
    }

    uint8_t healthFlags(unsigned long now)
    {
        return (isHomed() ? 1 : 0) | (getLatestSensorSample().valid ? 2 : 0) |
            (hasFreshValidDistance(now) ? 4 : 0) |
            (static_cast<uint32_t>(now - lastCommunication) >=
             Config::COMMUNICATION_TIMEOUT_MS ? 8 : 0);
    }

    int64_t absoluteLong(int64_t value) { return value < 0 ? -value : value; }

    FaultCode homingFault(HomingResult result)
    {
        switch (result)
        {
            case HomingResult::InvalidConfiguration: return FaultCode::HomingInvalidConfiguration;
            case HomingResult::SeekNoMovement: return FaultCode::HomingSeekNoMovement;
            case HomingResult::SeekReverseMovement: return FaultCode::HomingSeekReverse;
            case HomingResult::SeekTimeout: return FaultCode::HomingSeekTimeout;
            case HomingResult::BackoffNoMovement: return FaultCode::HomingBackoffNoMovement;
            case HomingResult::BackoffReverseMovement: return FaultCode::HomingBackoffReverse;
            case HomingResult::BackoffStall: return FaultCode::HomingBackoffStall;
            case HomingResult::BackoffTimeout: return FaultCode::HomingBackoffTimeout;
            default: return FaultCode::HomingZeroing;
        }
    }

    void latchFault(FaultCode code, MotorDirection direction, uint8_t pwm)
    {
        if (state == LifterState::Fault)
        {
            stopMotor();
            return;
        }
        const unsigned long now = millis();
        snapshot.position = getEncoderPosition();
        snapshot.displacement = recentDisplacement;
        snapshot.target = moveTarget;
        snapshot.sensorAge = sampleAge(now);
        snapshot.elapsed = boundedInt32(static_cast<uint32_t>(now - operationStart));
        snapshot.code = static_cast<uint8_t>(code);
        snapshot.state = static_cast<uint8_t>(state);
        snapshot.command = operationCommand;
        snapshot.sequence = operationSequence;
        snapshot.output = static_cast<uint8_t>(direction);
        snapshot.pwm = pwm;
        snapshot.flags = healthFlags(now);
        if (faultOccurrences != UINT16_MAX) ++faultOccurrences;
        stopMotor();
        cancelHoming();
        fault = code;
        enterState(LifterState::Fault);
        trackingMove = false;
        moveSettling = false;
        invalidateHome();
        sendPacket(Response::Fault, operationSequence, getEncoderPosition(),
                   static_cast<uint8_t>(code));
    }

    void latchFault(FaultCode code)
    {
        latchFault(code, getMotorDirection(), getAppliedPwm());
    }

    bool prerequisitesExceptSensor()
    {
        return Config::COMMISSIONING_COMPLETE && Config::MOTOR_DIRECTION_VERIFIED &&
            Config::HOMING_VERIFIED && Config::TRAVEL_LIMITS_VERIFIED &&
            Config::FEEDBACK_DIRECTION_VERIFIED &&
            (Config::DISTANCE_CHANGE_PER_POSITIVE_MOTION == 1 ||
             Config::DISTANCE_CHANGE_PER_POSITIVE_MOTION == -1);
    }

    void startMove(long target, uint8_t sequence, unsigned long now,
                   bool fromTracking, MotionMode mode = MotionMode::Normal)
    {
        moveSettling = false;
        trackingMoveAborted = false;
        moveTarget = target;
        operationSequence = sequence;
        operationStart = now;
        lastProgressTime = now;
        lastProgressPosition = getEncoderPosition();
        observedPosition = lastProgressPosition;
        recentDisplacement = 0;
        trackingMove = fromTracking;
        motionMode = mode;
        const MotorDirection direction = target > lastProgressPosition
            ? MotorDirection::Positive : MotorDirection::Negative;
        const bool nearTarget = absoluteLong(static_cast<int64_t>(target) -
                                             lastProgressPosition) <= Config::MOVE_DECEL_WINDOW_COUNTS;
        commandMotor(direction, nearTarget ? Config::MOTOR_APPROACH_PWM : Config::MOTOR_RUN_PWM, now);
    }

    void beginMoveSettling(unsigned long now, long position)
    {
        stopMotor();
        moveSettling = true;
        outputDisabledAt = lastProgressTime = now;
        cutoffPosition = lastProgressPosition = position;
    }

    bool updateMove(unsigned long now)
    {
        const long position = getEncoderPosition();
        bool positionAllowed = ControlLogic::withinLimits(
            position, Config::TRAVEL_MIN_COUNTS, Config::TRAVEL_MAX_COUNTS);
        if (motionMode == MotionMode::CommissioningJog)
            positionAllowed = absoluteLong(position) <=
                Config::COMMISSIONING_MAX_JOG_COUNTS;
        else if (motionMode == MotionMode::TravelSurvey)
            positionAllowed = ControlLogic::withinLimits(
                position, Config::TRAVEL_SURVEY_MIN_COUNTS,
                Config::TRAVEL_SURVEY_MAX_COUNTS);
        if (!positionAllowed)
        {
            latchFault(FaultCode::TravelLimit);
            return false;
        }
        if (moveSettling)
        {
            if (isMotorRunning())
            {
                latchFault(FaultCode::InvalidState);
                return false;
            }
            if (absoluteLong(static_cast<int64_t>(position) - cutoffPosition) >
                    Config::MOVE_MAX_COAST_COUNTS ||
                static_cast<uint32_t>(now - outputDisabledAt) >= Config::MOVE_SETTLE_TIMEOUT_MS)
            {
                latchFault(FaultCode::MoveSettling);
                return false;
            }
            if (position != lastProgressPosition)
            {
                lastProgressPosition = position;
                lastProgressTime = now;
            }
            if (static_cast<uint32_t>(now - lastProgressTime) < Config::MOVE_QUIET_MS)
                return false;
            if (!trackingMoveAborted &&
                absoluteLong(static_cast<int64_t>(moveTarget) - position) >
                    Config::MOVE_SETTLED_TOLERANCE_COUNTS)
            {
                latchFault(FaultCode::MoveSettling);
                return false;
            }
            moveSettling = false;
            if (!trackingMove)
                sendPacket(Response::MoveComplete, operationSequence, position);
            return true;
        }
        const int64_t remaining = static_cast<int64_t>(moveTarget) - position;
        const MotorDirection direction = getMotorDirection();
        const int64_t progress = (static_cast<int64_t>(position) - lastProgressPosition) *
            (direction == MotorDirection::Positive ? 1 : -1);
        if (direction != MotorDirection::Stopped && progress <= -Config::MOVE_MIN_PROGRESS_COUNTS)
        {
            latchFault(FaultCode::MoveReverse);
            return false;
        }
        const unsigned long stallTime = motionMode == MotionMode::TravelSurvey
            ? Config::TRAVEL_SURVEY_STALL_TIME_MS : Config::MOVE_STALL_TIME_MS;
        const unsigned long moveTimeout = motionMode == MotionMode::TravelSurvey
            ? Config::TRAVEL_SURVEY_TIMEOUT_MS : Config::MOVE_TIMEOUT_MS;
        if (static_cast<uint32_t>(now - operationStart) >= moveTimeout)
        {
            latchFault(FaultCode::MoveTimeout);
            return false;
        }
        if (static_cast<uint32_t>(now - lastProgressTime) >= stallTime)
        {
            latchFault(FaultCode::MoveStall);
            return false;
        }
        const bool reached = absoluteLong(remaining) <= Config::MOVE_TOLERANCE_COUNTS ||
            (getMotorDirection() == MotorDirection::Positive && remaining < 0) ||
            (getMotorDirection() == MotorDirection::Negative && remaining > 0);
        if (reached)
        {
            beginMoveSettling(now, position);
            return false;
        }
        if (!isMotorRunning())
        {
            latchFault(FaultCode::MotorCommandTimeout);
            return false;
        }
        if (absoluteLong(remaining) <= Config::MOVE_DECEL_WINDOW_COUNTS)
            commandMotor(getMotorDirection(), Config::MOTOR_APPROACH_PWM, now);
        if (progress >= Config::MOVE_MIN_PROGRESS_COUNTS)
        {
            lastProgressPosition = position;
            lastProgressTime = now;
            finishMotorStartBoost();
        }
        return false;
    }

    void sendTelemetry(unsigned long now)
    {
        if (!telemetryEnabled || static_cast<uint32_t>(now - lastTelemetry) < Config::TELEMETRY_INTERVAL_MS)
            return;
        lastTelemetry = now;
        const SensorSample& sample = getLatestSensorSample();
        const uint8_t stateFlag = static_cast<uint8_t>(state) & 0x0F;
        const uint8_t distanceFlags = stateFlag | 0x40 | (sample.valid ? 0x80 : 0) |
            (hasFreshValidDistance(now) ? 0x20 : 0) | (isHomed() ? 0x10 : 0);
        sendPacket(Response::Distance, telemetrySequence,
                   sample.valid ? static_cast<int32_t>(sample.distanceMm) : -1,
                   distanceFlags);
        sendPacket(Response::Encoder, telemetrySequence, getEncoderPosition(), stateFlag);
        sendPacket(Response::SensorDiagnostic, telemetrySequence,
                   getSensorDiagnosticRaw(), getSensorDiagnosticFlags());
        ++telemetrySequence;
    }

    void updateTracking(unsigned long now)
    {
        if (!prerequisitesExceptSensor() || !isHomed())
        {
            latchFault(FaultCode::TravelLimit);
            return;
        }
        const bool usable = hasFreshValidDistance(now);
        if (!usable)
        {
            if (static_cast<uint32_t>(now - lastUsableDistance) >= Config::SENSOR_TIMEOUT_MS)
            {
                latchFault(FaultCode::SensorTimeout);
                return;
            }
            postMoveSamples = 0;
            if (trackingMove && !moveSettling)
            {
                trackingMoveAborted = true;
                beginMoveSettling(now, getEncoderPosition());
            }
        }
        else lastUsableDistance = getLastValidDistanceTime();

        if (trackingMove)
        {
            if (updateMove(now))
            {
                trackingMove = false;
                trackingSettledFrom = now;
                trackingSettling = true;
                postMoveSamples = 0;
            }
            return;
        }
        if (!usable) return;
        const SensorSample& sample = getLatestSensorSample();
        if (sample.timestamp == lastTrackingSample) return;
        lastTrackingSample = sample.timestamp;
        if (trackingSettling)
        {
            const uint32_t sampleOffset = static_cast<uint32_t>(sample.timestamp - trackingSettledFrom);
            if (sampleOffset > static_cast<uint32_t>(now - trackingSettledFrom) ||
                sampleOffset < Config::TRACKING_SETTLE_MS ||
                ++postMoveSamples < Config::SENSOR_FILTER_SAMPLES) return;
            trackingSettling = false;
        }
        const ControlLogic::Correction correction = ControlLogic::trackingCorrection(
            getEncoderPosition(), true, getFilteredDistance(), getTrackingStandoff(),
            Config::TRACKING_DEADBAND_MM +
                (trackingHolding ? Config::TRACKING_HOLD_HYSTERESIS_MM : 0),
            Config::DISTANCE_CHANGE_PER_POSITIVE_MOTION,
            Config::ENCODER_COUNTS_PER_MM,
            Config::TRACKING_MIN_CORRECTION_COUNTS,
            Config::TRACKING_MAX_CORRECTION_COUNTS,
            Config::TRAVEL_MIN_COUNTS, Config::TRAVEL_MAX_COUNTS);
        if (correction.status == ControlLogic::CorrectionStatus::Hold)
        {
            trackingHolding = true;
            stopMotor();
            resetTrackingMonitor();
            return;
        }
        if (correction.status == ControlLogic::CorrectionStatus::AtLimit ||
            (correction.status == ControlLogic::CorrectionStatus::Move &&
             absoluteLong(static_cast<int64_t>(correction.targetPosition) - getEncoderPosition()) <
                 Config::TRACKING_MIN_CORRECTION_COUNTS))
        {
            latchFault(FaultCode::TrackingAtLimit);
            return;
        }
        if (correction.status != ControlLogic::CorrectionStatus::Move) return;
        const uint16_t absoluteError = static_cast<uint16_t>(
            correction.errorMm < 0 ? -correction.errorMm : correction.errorMm);
        if (!recordTrackingError(absoluteError))
        {
            latchFault(FaultCode::TrackingDiverging);
            return;
        }
        trackingHolding = false;
        startMove(correction.targetPosition, operationSequence, now, true);
    }
}

void initialiseStateMachine(bool sensorInitialised, unsigned long now)
{
    stopMotor();
    cancelHoming();
    invalidateHome();
    trackingMove = false;
    trackingSettling = false;
    lastCommunication = now;
    operationStart = now;
    operationSequence = 0;
    operationCommand = 0;
    moveTarget = 0;
    moveSettling = false;
    cutoffPosition = 0;
    observedPosition = getEncoderPosition();
    recentDisplacement = 0;
    transitions = faultOccurrences = 0;
    previousState = LifterState::Idle;
    snapshot = {};
    resetTrackingMonitor();
    telemetryEnabled = false;
    fault = FaultCode::None;
    state = LifterState::Idle;
    lastTelemetry = now;
    if (!sensorInitialised)
    {
        operationSequence = 0;
        latchFault(FaultCode::SensorInitialisation);
        return;
    }
    if (Config::AUTO_HOME_ON_STARTUP && Config::COMMISSIONING_COMPLETE &&
        Config::MOTOR_DIRECTION_VERIFIED && Config::HOMING_VERIFIED)
        requestHoming(0, now);
}

void updateStateMachine(unsigned long now)
{
    if (consumeEncoderOverflow() && state != LifterState::Fault)
        latchFault(FaultCode::EncoderDiscontinuity);
    updateMotor(now);
    const long position = getEncoderPosition();
    if (position != observedPosition)
    {
        if (state == LifterState::HomeCandidate)
            latchFault(FaultCode::HomingZeroing);
        const int64_t delta = static_cast<int64_t>(position) - observedPosition;
        recentDisplacement = boundedInt32(delta);
        observedPosition = position;
        // Reject discontinuities larger than the widest allowed homing seek.
        // A physical encoder-rate limit requires commissioning measurements.
        if (absoluteLong(delta) > Config::HOME_MAX_SEEK_COUNTS && state != LifterState::Fault)
            latchFault(FaultCode::EncoderDiscontinuity);
    }
    if ((state == LifterState::Idle || state == LifterState::HomeCandidate ||
         (state == LifterState::Tracking && !trackingMove)) && isMotorRunning())
        latchFault(FaultCode::InvalidState);
    if (state == LifterState::Homing)
    {
        const MotorDirection direction = getMotorDirection();
        const uint8_t pwm = getAppliedPwm();
        const HomingResult result = updateHoming(now);
        if (result == HomingResult::ReferenceCandidate)
        {
            enterState(LifterState::HomeCandidate);
            sendPacket(Response::HomeCandidate, operationSequence, getEncoderPosition());
        }
        else if (result != HomingResult::InProgress)
            latchFault(homingFault(result), direction, pwm);
    }
    else if (state == LifterState::Moving)
    {
        if (updateMove(now) && state != LifterState::Fault) enterState(LifterState::Idle);
    }
    else if (state == LifterState::Tracking) updateTracking(now);
    else if (state != LifterState::Idle && state != LifterState::Fault &&
             state != LifterState::HomeCandidate)
        latchFault(FaultCode::InvalidState);
    sendTelemetry(now);
}

void renewCommunication(unsigned long now) { lastCommunication = now; }

void checkCommunication(unsigned long now)
{
    if ((state == LifterState::Moving || state == LifterState::Homing ||
         state == LifterState::HomeCandidate || state == LifterState::Tracking) &&
        static_cast<uint32_t>(now - lastCommunication) >= Config::COMMUNICATION_TIMEOUT_MS)
        latchFault(FaultCode::CommunicationTimeout);
}

void reportControlCutoff() { latchFault(FaultCode::ControlCutoff); }

RequestResult confirmHome(uint8_t sequence, unsigned long)
{
    if (state != LifterState::HomeCandidate || sequence != operationSequence)
        return RequestResult::InvalidState;
    if (!acceptHomeReference())
    {
        latchFault(FaultCode::HomingZeroing);
        return RequestResult::InvalidState;
    }
    observedPosition = getEncoderPosition();
    enterState(LifterState::Idle);
    sendPacket(Response::HomeComplete, sequence, getEncoderPosition());
    return RequestResult::Accepted;
}

RequestResult requestHoming(uint8_t sequence, unsigned long now)
{
    if (state == LifterState::Fault) return RequestResult::InvalidState;
    if (state != LifterState::Idle) return RequestResult::Busy;
    if (!Config::MOTOR_DIRECTION_VERIFIED) return RequestResult::NotCommissioned;
    operationSequence = sequence;
    operationCommand = static_cast<uint8_t>(Command::Home);
    operationStart = now;
    moveTarget = 0; // Homing is phase-driven and has no absolute target.
    if (!startHoming(now)) return RequestResult::InvalidState;
    observedPosition = getEncoderPosition();
    recentDisplacement = 0;
    enterState(LifterState::Homing);
    renewCommunication(now);
    return RequestResult::Accepted;
}

RequestResult requestMoveAbsolute(uint8_t sequence, long target, unsigned long now)
{
    if (state == LifterState::Fault) return RequestResult::InvalidState;
    if (state != LifterState::Idle) return RequestResult::Busy;
    if (!isHomed()) return RequestResult::NotHomed;
    if (!Config::TRAVEL_LIMITS_VERIFIED) return RequestResult::NotCommissioned;
    if (!ControlLogic::withinLimits(target, Config::TRAVEL_MIN_COUNTS,
                                    Config::TRAVEL_MAX_COUNTS))
        return RequestResult::OutOfRange;
    const long position = getEncoderPosition();
    if (!ControlLogic::withinLimits(position, Config::TRAVEL_MIN_COUNTS, Config::TRAVEL_MAX_COUNTS))
        return RequestResult::OutOfRange;
    if (absoluteLong(static_cast<int64_t>(target) - position) <= Config::MOVE_TOLERANCE_COUNTS)
    {
        sendPacket(Response::MoveComplete, sequence, getEncoderPosition());
        return RequestResult::Accepted;
    }
    enterState(LifterState::Moving);
    renewCommunication(now);
    operationCommand = static_cast<uint8_t>(Command::MoveAbsolute);
    startMove(target, sequence, now, false);
    return RequestResult::Accepted;
}

RequestResult requestMoveRelative(uint8_t sequence, long offset, unsigned long now)
{
    if (state == LifterState::Fault) return RequestResult::InvalidState;
    if (state != LifterState::Idle) return RequestResult::Busy;
    if (!isHomed() && Config::COMMISSIONING_JOG_ENABLED)
    {
        if (offset == 0 || absoluteLong(offset) > Config::COMMISSIONING_MAX_JOG_COUNTS)
            return RequestResult::OutOfRange;
        // The temporary encoder origin bounds a supervised commissioning jog.
        setEncoderPosition(0);
        observedPosition = 0;
        enterState(LifterState::Moving);
        renewCommunication(now);
        operationCommand = static_cast<uint8_t>(Command::MoveRelative);
        startMove(offset, sequence, now, false, MotionMode::CommissioningJog);
        return RequestResult::Accepted;
    }
    if (!isHomed()) return RequestResult::NotHomed;

    if (Config::TRAVEL_SURVEY_ENABLED && !Config::TRAVEL_LIMITS_VERIFIED)
    {
        ControlLogic::TravelSurveyPrerequisites prerequisites = {};
        prerequisites.enabled = Config::TRAVEL_SURVEY_ENABLED;
        prerequisites.commissioningComplete = Config::COMMISSIONING_COMPLETE;
        prerequisites.motorDirectionVerified = Config::MOTOR_DIRECTION_VERIFIED;
        prerequisites.homed = isHomed();
        prerequisites.homingVerified = Config::HOMING_VERIFIED;
        prerequisites.travelLimitsVerified = Config::TRAVEL_LIMITS_VERIFIED;
        prerequisites.automaticHoming = Config::AUTO_HOME_ON_STARTUP;
        prerequisites.automaticTracking = Config::AUTO_TRACK_ON_STARTUP;
        const ControlLogic::TravelSurveyDecision decision =
            ControlLogic::travelSurveyMove(
                prerequisites, getEncoderPosition(), offset,
                Config::TRAVEL_SURVEY_MAX_STEP_COUNTS,
                Config::TRAVEL_SURVEY_MIN_COUNTS,
                Config::TRAVEL_SURVEY_MAX_COUNTS);
        if (decision.status == ControlLogic::TravelSurveyStatus::Accepted)
        {
            enterState(LifterState::Moving);
            renewCommunication(now);
            operationCommand = static_cast<uint8_t>(Command::MoveRelative);
            startMove(decision.targetPosition, sequence, now, false,
                      MotionMode::TravelSurvey);
            return RequestResult::Accepted;
        }
        if (decision.status == ControlLogic::TravelSurveyStatus::StepTooLarge ||
            decision.status == ControlLogic::TravelSurveyStatus::OutsideEnvelope ||
            decision.status == ControlLogic::TravelSurveyStatus::TowardUpperStop ||
            decision.status == ControlLogic::TravelSurveyStatus::InvalidEnvelope)
            return RequestResult::OutOfRange;
        return RequestResult::NotCommissioned;
    }

    const long position = getEncoderPosition();
    const int64_t candidate = static_cast<int64_t>(position) + offset;
    if (candidate < LONG_MIN || candidate > LONG_MAX)
        return RequestResult::OutOfRange;
    const long target = static_cast<long>(candidate);
    const RequestResult result = requestMoveAbsolute(sequence, target, now);
    if (result == RequestResult::Accepted && state == LifterState::Moving)
        operationCommand = static_cast<uint8_t>(Command::MoveRelative);
    return result;
}

RequestResult requestStartTracking(uint8_t sequence, unsigned long now)
{
    if (state == LifterState::Fault) return RequestResult::InvalidState;
    if (state != LifterState::Idle) return RequestResult::Busy;
    if (!prerequisitesExceptSensor()) return RequestResult::NotCommissioned;
    if (!isHomed()) return RequestResult::NotHomed;
    if (!hasFreshValidDistance(now)) return RequestResult::SensorInvalid;
    operationSequence = sequence;
    operationStart = now;
    operationCommand = static_cast<uint8_t>(Command::StartTracking);
    moveTarget = getEncoderPosition();
    lastUsableDistance = getLastValidDistanceTime();
    trackingSettling = false;
    renewCommunication(now);
    lastTrackingSample = 0;
    trackingHolding = false;
    trackingMove = false;
    resetTrackingMonitor();
    enterState(LifterState::Tracking);
    return RequestResult::Accepted;
}

RequestResult requestStopTracking()
{
    if (state != LifterState::Tracking) return RequestResult::InvalidState;
    stopMotor();
    trackingMove = false;
    moveSettling = false;
    enterState(LifterState::Idle);
    return RequestResult::Accepted;
}

void requestStop()
{
    stopMotor();
    cancelHoming();
    trackingMove = false;
    moveSettling = false;
    if (state != LifterState::Fault) enterState(LifterState::Idle);
}

bool clearFault()
{
    if (state != LifterState::Fault) return false;
    stopMotor();
    if (fault == FaultCode::SensorTimeout && !hasFreshValidDistance(millis()))
        return false;
    if (fault == FaultCode::SensorInitialisation && !initialiseDistanceSensor())
        return false;
    fault = FaultCode::None;
    enterState(LifterState::Idle);
    invalidateHome();
    resetTrackingMonitor();
    return true;
}

void setTelemetryEnabled(bool enabled) { telemetryEnabled = enabled; }
bool isTelemetryEnabled() { return telemetryEnabled; }
LifterState getLifterState() { return state; }
FaultCode getFaultCode() { return fault; }

#ifdef UNIT_TEST
void testBeginMove(long target, unsigned long now, bool travelSurvey)
{
    enterState(LifterState::Moving);
    renewCommunication(now);
    startMove(target, 0, now, false,
              travelSurvey ? MotionMode::TravelSurvey : MotionMode::Normal);
}

void testSetLifterState(LifterState newState) { state = newState; }
#endif

bool readDiagnostic(uint8_t page, unsigned long now, int32_t& value, uint8_t& flags)
{
    switch (page)
    {
        case 1: value = getEncoderPosition(); flags = healthFlags(now); break;
        case 2: value = recentDisplacement; flags = static_cast<uint8_t>(state); break;
        case 3: value = moveTarget; flags = operationCommand; break;
        case 4: value = sampleAge(now); flags = getLatestSensorSample().rangeStatus; break;
        case 5:
            value = boundedInt32(static_cast<uint32_t>(now - operationStart));
            flags = operationSequence;
            break;
        case 6: value = getAppliedPwm(); flags = static_cast<uint8_t>(getMotorDirection()); break;
        case 7:
            value = transitions;
            flags = (static_cast<uint8_t>(previousState) << 4) | static_cast<uint8_t>(state);
            break;
        case 8: value = faultOccurrences; flags = static_cast<uint8_t>(fault); break;
        case 9: value = snapshot.position; flags = snapshot.code; break;
        case 10: value = snapshot.displacement; flags = snapshot.state; break;
        case 11: value = snapshot.target; flags = snapshot.command; break;
        case 12: value = snapshot.elapsed; flags = snapshot.sequence; break;
        case 13: value = snapshot.sensorAge; flags = snapshot.flags; break;
        case 14: value = snapshot.pwm; flags = snapshot.output; break;
        case 21: value = Config::ENCODER_COUNTS_PER_MM; flags = 0; break;
        case 22: value = cutoffPosition; flags = moveSettling ? 1 : 0; break;
        case 23: value = getTrackingStandoff(); flags = 0; break;
        default: return false;
    }
    return true;
}
