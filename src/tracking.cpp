#include "tracking.hpp"

#include "config.hpp"

namespace
{
    uint16_t target = Config::TARGET_STANDOFF_MM;
    uint16_t referenceError = 0xFFFF;
    uint8_t nonImproving = 0;
}

void resetTrackingMonitor()
{
    referenceError = 0xFFFF;
    nonImproving = 0;
}

bool setTrackingStandoff(uint16_t millimetres)
{
    if (millimetres == 0 || millimetres > 2000) return false;
    target = millimetres;
    resetTrackingMonitor();
    return true;
}

uint16_t getTrackingStandoff() { return target; }

bool recordTrackingError(uint16_t error)
{
    if (referenceError == 0xFFFF || error + Config::TRACKING_MIN_IMPROVEMENT_MM <= referenceError)
    {
        referenceError = error;
        nonImproving = 0;
    }
    else ++nonImproving;
    return nonImproving < Config::TRACKING_MAX_NON_IMPROVING_CORRECTIONS;
}
