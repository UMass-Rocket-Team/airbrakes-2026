#pragma once

#include "Config.h"

class VerticalKalman {
public:
    void reset(float altitude_m = 0.0f, float velocity_mps = 0.0f);
    void predict(float verticalAccel_mps2, float dt_s);
    void updateAltitude(float altitude_m, float noiseStd_m);
    void updateVelocity(float velocity_mps, float noiseStd_mps);

    float altitude() const { return _altitude_m; }
    float velocity() const { return _velocity_mps; }

private:
    void scalarUpdate(float measurement, float h0, float h1, float variance);

    float _altitude_m = 0.0f;
    float _velocity_mps = 0.0f;

    // 2x2 covariance matrix for [altitude, velocity]
    float _p00 = 25.0f;
    float _p01 = 0.0f;
    float _p10 = 0.0f;
    float _p11 = 25.0f;
};
