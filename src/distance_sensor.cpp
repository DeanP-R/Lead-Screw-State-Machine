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
    unsigned long lastPoll = 0;
    bool ranging = false;

    bool addressRegister(uint16_t reg)
    {
        Wire.beginTransmission(Config::SENSOR_I2C_ADDRESS);
        return Wire.write(static_cast<uint8_t>(reg >> 8)) == 1 &&
            Wire.write(static_cast<uint8_t>(reg)) == 1;
    }

    bool writeRegister(uint16_t reg, uint8_t value)
    {
        return addressRegister(reg) && Wire.write(value) == 1 &&
            Wire.endTransmission() == 0 && !Wire.getWireTimeoutFlag();
    }

    bool readRegister(uint16_t reg, uint8_t& value)
    {
        if (!addressRegister(reg) || Wire.endTransmission() != 0 ||
            Wire.requestFrom(Config::SENSOR_I2C_ADDRESS, uint8_t(1)) != 1 ||
            Wire.getWireTimeoutFlag()) return false;
        const int byte = Wire.read();
        if (byte < 0) return false;
        value = static_cast<uint8_t>(byte);
        return true;
    }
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
    Wire.setWireTimeout(Config::WIRE_TIMEOUT_US, true);
    Wire.clearWireTimeoutFlag();
    modelId = 0xFF;
    initialised = readRegister(VL6180X::IDENTIFICATION__MODEL_ID, modelId) &&
        modelId == 0xB4;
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
    uint8_t interruptConfig = 0;
    initialised = initialised && !Wire.getWireTimeoutFlag() &&
        readRegister(VL6180X::SYSTEM__INTERRUPT_CONFIG_GPIO, interruptConfig) &&
        (interruptConfig & 0x07) == 0x04;
    ranging = false;
    lastAttempt = millis();
    rangeScaling = initialised ? sensor.getScaling() : 0;
    latest = SensorSample {};
    sampleCount = sampleIndex = consecutiveValid = 0;
    lastValid = 0;
    return initialised;
}

void updateDistanceSensor(unsigned long now)
{
    if (!initialised) return;
    Wire.clearWireTimeoutFlag();
    bool ok = true;
    uint8_t status = 0xFF;
    uint8_t range = 0;
    if (!ranging)
    {
        if (static_cast<uint32_t>(now - lastAttempt) < Config::SENSOR_SAMPLE_INTERVAL_MS)
            return;
        lastAttempt = now;
        lastPoll = now;
        ok = writeRegister(VL6180X::SYSTEM__INTERRUPT_CLEAR, 0x01) &&
            writeRegister(VL6180X::SYSRANGE__START, 0x01);
        ranging = ok;
    }
    else if (static_cast<uint32_t>(now - lastPoll) < 2) return;

    if (ranging)
    {
        lastPoll = now;
        uint8_t ready = 0;
        if (static_cast<uint32_t>(now - lastAttempt) >= Config::SENSOR_IO_TIMEOUT_MS)
            ok = false;
        else
        {
            ok = readRegister(VL6180X::RESULT__INTERRUPT_STATUS_GPIO, ready);
            if (ok && (ready & 0x07) != 0x04) return;
            if (ok)
                ok = readRegister(VL6180X::RESULT__RANGE_STATUS, status) &&
                    readRegister(VL6180X::RESULT__RANGE_VAL, range) &&
                    writeRegister(VL6180X::SYSTEM__INTERRUPT_CLEAR, 0x01);
        }
    }
    ranging = false;
    latest.timestamp = now;
    latest.timedOut = !ok;
    latest.rangeStatus = ok ? status >> 4 : 0xFF;
    latest.distanceMm = static_cast<uint16_t>(range) * rangeScaling;
    latest.valid = ok && latest.rangeStatus == VL6180X_ERROR_NONE;
    if (!latest.valid)
    {
        sampleCount = sampleIndex = consecutiveValid = 0;
        return;
    }

    lastValid = latest.timestamp;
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
        static_cast<uint32_t>(now - lastValid) < Config::SENSOR_TIMEOUT_MS;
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
