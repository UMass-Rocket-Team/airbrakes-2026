#pragma once

#include "Types.h"
#include "Config.h"

class AttitudeEstimator {
public:
    void reset();
    void setGyroBias(const Vec3& bias_radps) { _gyroBias = bias_radps; }
    void update(const ImuSample& imu, float dt_s, bool allowGravityCorrection, NavigationUpdateFlags& flags);

    const Quaternion& quaternion() const { return _q; }
    EulerAnglesRad euler() const { return quaternionToEuler(_q); }

private:
    Quaternion _q;
    Vec3 _gyroBias;
};
