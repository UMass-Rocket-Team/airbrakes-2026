#include "AttitudeEstimator.h"
#include <math.h>

void AttitudeEstimator::reset() {
    _q = Quaternion{};
    _gyroBias = Vec3{};
}

void AttitudeEstimator::update(const ImuSample& imu, float dt_s, bool allowGravityCorrection, NavigationUpdateFlags& flags) {
    if (!imu.valid || dt_s <= 0.0f) {
        return;
    }

    Vec3 gyro = imu.gyro_radps - _gyroBias;

    if (allowGravityCorrection) {
        const float accelNorm = imu.accel_mps2.norm();
        const float accelG = accelNorm / cfg::G_MPS2;
        if (accelG >= cfg::ACCEL_GRAVITY_CORRECTION_MIN_G && accelG <= cfg::ACCEL_GRAVITY_CORRECTION_MAX_G) {
            // At rest, accelerometer proper acceleration points "up". Use it to correct roll/pitch.
            const Vec3 measuredUpBody = imu.accel_mps2.normalized();
            const Vec3 estimatedUpBody = _q.inverseRotate(Vec3{0.0f, 0.0f, 1.0f}).normalized();
            const Vec3 errorBody = Vec3::cross(estimatedUpBody, measuredUpBody);
            gyro += errorBody * cfg::ATTITUDE_GRAVITY_KP;
            flags.gravity_correction_used = true;
        }
    }

    _q.integrateGyroRadps(gyro, dt_s);
}
