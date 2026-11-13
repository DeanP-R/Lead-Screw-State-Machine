#include <Wire.h>
#include <VL6180X.h>

#include "config.hpp"
#include "distance_sensor.hpp"

namespace
{
    VL6180X sensor;
    SensorSample latest;
    bool initialised = false;
    uint8_t modelId = 0xFF;
    uint8_t rangeScaling = 0;
    unsigned long lastAttempt = 0;
    unsigned long lastValid = 0;
    uint16_t samples[Config::SENSOR_FILTER_SAMPLES] = {};
    uint8_t sampleCount = 0;
    uint8_t sampleIndex = 0;
    uint8_t consecutiveValid = 0;
    uint16_t filtered = 0;

    uint16_t median()
    {
        uint16_t ordered[Config::SENSOR_FILTER_SAMPLES] = {};
        for (uint8_t i = 0; i < sampleCount; ++i) ordered[i] = samples[i];
        for (uint8_t i = 1; i < sampleCount; ++i)
        {
            const uint16_t value = ordered[i];
            int8_t j = static_cast<int8_t>(i) - 1;
            while (j >= 0 && ordered[j] > value)
            {
                ordered[j + 1] = ordered[j];
                --j;
            }
            ordered[j + 1] = value;
        }
        return sampleCount == 0 ? 0 : ordered[sampleCount / 2];
    }
}

bool initialiseDistanceSensor()
{
    Wire.begin();
    sensor.setTimeout(Config::SENSOR_IO_TIMEOUT_MS);

    // Pololu VL6180X::init() returns void, so identify the device and check
    // the I2C transaction status before applying its mandatory settings.
    modelId = sensor.readReg(VL6180X::IDENTIFICATION__MODEL_ID);
    initialised = sensor.last_status == 0 &&
        sensor.getAddress() == Config::SENSOR_I2C_ADDRESS && modelId == 0xB4;
    if (initialised)
    {
        sensor.init();
        initialised = sensor.last_status == 0;
    }
    if (initialised)
    {
        sensor.configureDefault();
        initialised = sensor.last_status == 0;
    }
    rangeScaling = initialised ? sensor.getScaling() : 0;
    latest = SensorSample {};
    sampleCount = sampleIndex = consecutiveValid = 0;
    lastValid = 0;
    return initialised;
}

void updateDistanceSensor(unsigned long now)
{
    if (now - lastAttempt < Config::SENSOR_SAMPLE_INTERVAL_MS) return;
    lastAttempt = now;
    latest.timestamp = now;
    if (!initialised)
    {
        latest.valid = false;
        latest.timedOut = false;
        latest.rangeStatus = 0xFF;
        consecutiveValid = 0;
        return;
    }

    latest.distanceMm = sensor.readRangeSingleMillimeters();
    const bool rangeReadFailed = sensor.last_status != 0;
    const bool measurementTimedOut = sensor.timeoutOccurred();
    const uint8_t status = sensor.readRangeStatus();
    const bool statusReadFailed = sensor.last_status != 0;
    latest.timedOut = measurementTimedOut || rangeReadFailed || statusReadFailed;
    latest.rangeStatus = statusReadFailed ? 0xFF : status;
    latest.valid = !latest.timedOut &&
        latest.rangeStatus == VL6180X_ERROR_NONE;
    if (!latest.valid)
    {
        consecutiveValid = 0;
        return;
    }

    lastValid = now;
    if (consecutiveValid < 0xFF) ++consecutiveValid;
    samples[sampleIndex] = latest.distanceMm;
    sampleIndex = (sampleIndex + 1U) % Config::SENSOR_FILTER_SAMPLES;
    if (sampleCount < Config::SENSOR_FILTER_SAMPLES) ++sampleCount;
    filtered = median();
}

const SensorSample& getLatestSensorSample() { return latest; }
bool hasFreshValidDistance(unsigned long now)
{
    return latest.valid && consecutiveValid >= Config::SENSOR_VALID_SAMPLES_REQUIRED &&
        now - lastValid <= Config::SENSOR_TIMEOUT_MS;
}
uint16_t getFilteredDistance() { return filtered; }
uint8_t getConsecutiveValidSamples() { return consecutiveValid; }
unsigned long getLastValidDistanceTime() { return lastValid; }

int32_t getSensorDiagnosticRaw()
{
    // Preserve the observed 0x01B400ss shape using real VL6180X values:
    // scaling, model ID 0xB4, timeout marker, and sensor range status.
    const uint32_t timeoutMarker = latest.timedOut ? 0x00000100UL : 0;
    return static_cast<int32_t>(
        (static_cast<uint32_t>(rangeScaling) << 24U) |
        (static_cast<uint32_t>(modelId) << 16U) |
        timeoutMarker | latest.rangeStatus);
}

uint8_t getSensorDiagnosticFlags()
{
    // Preserve the diagnostic flags consumed by the existing logger.
    return latest.valid ? 0x06 : 0x03;
}
