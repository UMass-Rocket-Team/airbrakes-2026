#pragma once

#include "Types.h"
#include "Config.h"

class EnergyAirbrakeController {
public:
    void begin();
    void reset();
    ControlOutput update(const EstimatedState& state, float dt_s);

private:
    float _integral = 0.0f;
    float _prevError = 0.0f;
    bool _hasPrev = false;
};
