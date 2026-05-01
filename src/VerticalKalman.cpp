#include "VerticalKalman.h"
#include <math.h>

void VerticalKalman::reset(float altitude_m, float velocity_mps) {
    _altitude_m = altitude_m;
    _velocity_mps = velocity_mps;
    _p00 = 25.0f;
    _p01 = 0.0f;
    _p10 = 0.0f;
    _p11 = 25.0f;
}

void VerticalKalman::predict(float verticalAccel_mps2, float dt_s) {
    if (dt_s <= 0.0f) return;
    if (dt_s > 0.2f) dt_s = 0.2f; // guard against long blocking pauses corrupting covariance

    _altitude_m += _velocity_mps * dt_s + 0.5f * verticalAccel_mps2 * dt_s * dt_s;
    _velocity_mps += verticalAccel_mps2 * dt_s;

    const float dt2 = dt_s * dt_s;
    const float dt3 = dt2 * dt_s;
    const float dt4 = dt2 * dt2;
    const float q = cfg::VERTICAL_ACCEL_PROCESS_NOISE;

    const float q00 = 0.25f * dt4 * q;
    const float q01 = 0.5f * dt3 * q;
    const float q10 = q01;
    const float q11 = dt2 * q;

    const float p00 = _p00 + dt_s * (_p10 + _p01) + dt2 * _p11 + q00;
    const float p01 = _p01 + dt_s * _p11 + q01;
    const float p10 = _p10 + dt_s * _p11 + q10;
    const float p11 = _p11 + q11;

    _p00 = p00; _p01 = p01; _p10 = p10; _p11 = p11;
}

void VerticalKalman::updateAltitude(float altitude_m, float noiseStd_m) {
    scalarUpdate(altitude_m, 1.0f, 0.0f, noiseStd_m * noiseStd_m);
}

void VerticalKalman::updateVelocity(float velocity_mps, float noiseStd_mps) {
    scalarUpdate(velocity_mps, 0.0f, 1.0f, noiseStd_mps * noiseStd_mps);
}

void VerticalKalman::scalarUpdate(float measurement, float h0, float h1, float variance) {
    const float hx = h0 * _altitude_m + h1 * _velocity_mps;
    const float innovation = measurement - hx;

    const float ph0 = _p00 * h0 + _p01 * h1;
    const float ph1 = _p10 * h0 + _p11 * h1;
    const float s = h0 * ph0 + h1 * ph1 + variance;
    if (s <= 1e-9f || !isfinite(s)) return;

    const float k0 = ph0 / s;
    const float k1 = ph1 / s;

    _altitude_m += k0 * innovation;
    _velocity_mps += k1 * innovation;

    const float p00 = (1.0f - k0*h0) * _p00 - k0*h1 * _p10;
    const float p01 = (1.0f - k0*h0) * _p01 - k0*h1 * _p11;
    const float p10 = -k1*h0 * _p00 + (1.0f - k1*h1) * _p10;
    const float p11 = -k1*h0 * _p01 + (1.0f - k1*h1) * _p11;

    _p00 = p00; _p01 = p01; _p10 = p10; _p11 = p11;
}
