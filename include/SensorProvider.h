#pragma once

#include <Arduino.h>
#include "Types.h"

class SensorProvider {
public:
    virtual ~SensorProvider() = default;
    virtual bool begin() = 0;
    virtual bool read(SensorFrame& out) = 0;
};

class MockSensorProvider final : public SensorProvider {
public:
    bool begin() override;
    bool read(SensorFrame& out) override;

private:
    uint32_t _t0_us = 0;
    uint32_t _lastGps_us = 0;
    float _altitude_m = 0.0f;
    float _velocity_mps = 0.0f;
    uint32_t _last_us = 0;
};

class ArduinoSensorProvider final : public SensorProvider {
public:
    bool begin() override;
    bool read(SensorFrame& out) override;
};
