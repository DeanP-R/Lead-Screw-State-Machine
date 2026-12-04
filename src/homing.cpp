#include "homing.hpp"

#include "config.hpp"
#include "encoder.hpp"
#include "motor_driver.hpp"

namespace
{
    enum class Phase : uint8_t { Idle, Seek, SeekSettle, Backoff, BackoffSettle, Candidate };
    Phase phase = Phase::Idle;
    bool homed = false;
    unsigned long phaseStart = 0;
    unsigned long lastProgressTime = 0;
    long phaseStartPosition = 0;
    long lastProgressPosition = 0;

    MotorDirection directionForSign(int8_t sign)
    {
        return sign > 0 ? MotorDirection::Positive : MotorDirection::Negative;
    }

    HomingResult finish(HomingResult result)
    {
        stopMotor();
        phase = Phase::Idle;
        if (result != HomingResult::Success) homed = false;
        return result;
    }

    void startSettling(Phase next, unsigned long now, long position)
    {
        stopMotor();
        phase = next;
        phaseStart = lastProgressTime = now;
        lastProgressPosition = position;
    }

    bool hasSettled(unsigned long now, long position)
    {
        if (position != lastProgressPosition)
        {
            lastProgressPosition = position;
            lastProgressTime = now;
        }
        return static_cast<uint32_t>(now - lastProgressTime) >= Config::HOME_SETTLE_MS;
    }

    void beginBackoff(unsigned long now)
    {
        phase = Phase::Backoff;
        phaseStart = now;
        phaseStartPosition = getEncoderPosition();
        lastProgressPosition = phaseStartPosition;
        lastProgressTime = now;
        commandMotor(directionForSign(-Config::HOME_SEEK_ENCODER_DIRECTION),
                     Config::MOTOR_HOMING_PWM, now);
    }
}

bool startHoming(unsigned long now)
{
    if (phase != Phase::Idle ||
        (Config::HOME_SEEK_ENCODER_DIRECTION != 1 &&
         Config::HOME_SEEK_ENCODER_DIRECTION != -1)) return false;
    homed = false;
    phase = Phase::Seek;
    phaseStart = now;
    phaseStartPosition = getEncoderPosition();
    lastProgressPosition = phaseStartPosition;
    lastProgressTime = now;
    commandMotor(directionForSign(Config::HOME_SEEK_ENCODER_DIRECTION),
                 Config::MOTOR_HOMING_PWM, now, Config::HOME_SEEK_MOTOR_TIMEOUT_MS);
    return true;
}

HomingResult updateHoming(unsigned long now)
{
    if (phase == Phase::Idle) return HomingResult::Cancelled;
    if (phase == Phase::Candidate) return HomingResult::ReferenceCandidate;
    const long position = getEncoderPosition();

    if (phase == Phase::Seek)
    {
        const int64_t signedTravel =
            (static_cast<int64_t>(position) - phaseStartPosition) * Config::HOME_SEEK_ENCODER_DIRECTION;
        if (static_cast<uint32_t>(now - phaseStart) > Config::HOME_REVERSE_GRACE_MS &&
            (signedTravel < -Config::HOME_REVERSE_LIMIT_COUNTS ||
             (static_cast<int64_t>(position) - lastProgressPosition) * Config::HOME_SEEK_ENCODER_DIRECTION
                 < -Config::HOME_REVERSE_LIMIT_COUNTS))
            return finish(HomingResult::SeekReverseMovement);
        if (signedTravel >= Config::HOME_MAX_SEEK_COUNTS)
            return finish(HomingResult::SeekTimeout);
        if (signedTravel >= Config::HOME_INITIAL_MOVEMENT_COUNTS &&
            position != lastProgressPosition)
        {
            if ((static_cast<int64_t>(position) - lastProgressPosition) *
                Config::HOME_SEEK_ENCODER_DIRECTION >=
                Config::HOME_MIN_PROGRESS_COUNTS)
            {
                lastProgressPosition = position;
                lastProgressTime = now;
                finishMotorStartBoost();
            }
        }
        const bool moved = signedTravel >= Config::HOME_INITIAL_MOVEMENT_COUNTS;
        const unsigned long stallWindow = moved ? Config::HOME_STALL_MS
                                                 : Config::HOME_INITIAL_STALL_MS;
        if (static_cast<uint32_t>(now - phaseStart) >= Config::HOME_SEEK_TIMEOUT_MS ||
            !isMotorRunning()) return finish(HomingResult::SeekTimeout);
        if (static_cast<uint32_t>(now - lastProgressTime) >= stallWindow)
        {
            if (!moved) return finish(HomingResult::SeekNoMovement);
            startSettling(Phase::SeekSettle, now, position);
            return HomingResult::InProgress;
        }
        return HomingResult::InProgress;
    }

    if (phase == Phase::SeekSettle)
    {
        const int64_t travel = (static_cast<int64_t>(position) - phaseStartPosition) *
            Config::HOME_SEEK_ENCODER_DIRECTION;
        if (travel >= Config::HOME_MAX_SEEK_COUNTS ||
            static_cast<uint32_t>(now - phaseStart) >= Config::HOME_SETTLE_TIMEOUT_MS)
            return finish(HomingResult::SeekTimeout);
        if (hasSettled(now, position)) beginBackoff(now);
        return HomingResult::InProgress;
    }

    if (phase == Phase::Backoff)
    {
        if (static_cast<uint32_t>(now - phaseStart) >= Config::HOME_BACKOFF_TIMEOUT_MS || !isMotorRunning())
            return finish(HomingResult::BackoffTimeout);
        const int64_t signedTravel =
            (static_cast<int64_t>(position) - phaseStartPosition) * -Config::HOME_SEEK_ENCODER_DIRECTION;
        if (static_cast<uint32_t>(now - phaseStart) > Config::HOME_REVERSE_GRACE_MS &&
            (signedTravel < -Config::HOME_REVERSE_LIMIT_COUNTS ||
             (static_cast<int64_t>(position) - lastProgressPosition) * -Config::HOME_SEEK_ENCODER_DIRECTION
                 < -Config::HOME_REVERSE_LIMIT_COUNTS))
            return finish(HomingResult::BackoffReverseMovement);
        if (signedTravel >= Config::HOME_BACKOFF_COUNTS)
        {
            startSettling(Phase::BackoffSettle, now, position);
            return HomingResult::InProgress;
        }
        if ((static_cast<int64_t>(position) - lastProgressPosition) *
            -Config::HOME_SEEK_ENCODER_DIRECTION >= Config::HOME_MIN_PROGRESS_COUNTS)
        {
            lastProgressPosition = position;
            lastProgressTime = now;
            finishMotorStartBoost();
        }
        if (static_cast<uint32_t>(now - lastProgressTime) >= Config::HOME_STALL_MS)
        {
            if (signedTravel < Config::HOME_INITIAL_MOVEMENT_COUNTS)
                return finish(HomingResult::BackoffNoMovement);
            return finish(HomingResult::BackoffStall);
        }
        return HomingResult::InProgress;
    }

    const int64_t backoff = (static_cast<int64_t>(phaseStartPosition) - position) *
        Config::HOME_SEEK_ENCODER_DIRECTION;
    if (backoff > Config::HOME_BACKOFF_COUNTS + Config::MOVE_MAX_COAST_COUNTS ||
        static_cast<uint32_t>(now - phaseStart) >= Config::HOME_SETTLE_TIMEOUT_MS)
        return finish(HomingResult::BackoffTimeout);
    if (!hasSettled(now, position)) return HomingResult::InProgress;
    if (backoff < Config::HOME_BACKOFF_COUNTS)
        return finish(HomingResult::BackoffReverseMovement);
    phaseStartPosition = position;
    phase = Phase::Candidate;
    return HomingResult::ReferenceCandidate;
}

bool acceptHomeReference()
{
    if (phase != Phase::Candidate) return false;
    if (!zeroEncoderIfAt(phaseStartPosition) || getEncoderPosition() != 0)
    {
        finish(HomingResult::ZeroingFailed);
        return false;
    }
    homed = true;
    finish(HomingResult::Success);
    return true;
}

void cancelHoming() { if (phase != Phase::Idle) finish(HomingResult::Cancelled); }
bool isHomingActive() { return phase != Phase::Idle; }
bool isHomed() { return homed; }
void invalidateHome() { homed = false; }
