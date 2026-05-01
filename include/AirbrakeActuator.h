#pragma once

#include <Arduino.h>
#include "Config.h"

class AirbrakeActuator {
public:
    bool begin();
    void writeDeployment(float deployment01);
    float lastDeployment() const { return _lastDeployment; }

private:
    float _lastDeployment = 0.0f;
};
