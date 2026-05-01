#include "SensorProvider.h"
#include "Config.h"
#include "Logger.h"
#include <math.h>

bool MockSensorProvider::begin() {
    _t0_us = micros();
    _last_us = _t0_us;
    _lastGps_us = 0;
    _altitude_m = 0.0f;
    _velocity_mps = 0.0f;
    LOGI("sensors", "mock sensor provider enabled");
    return true;
}

bool MockSensorProvider::read(SensorFrame& out) {
    const uint32_t now = micros();
    const float t = (now - _t0_us) * 1.0e-6f;
    const float dt = (now - _last_us) * 1.0e-6f;
    _last_us = now;

    // Synthetic vertical profile:
    // 0-3 s pad idle, 3-6 s boost, 6+ s ballistic coast/descent.
    float inertial_accel_mps2 = 0.0f;
    if (t < 3.0f) {
        inertial_accel_mps2 = 0.0f;
    } else if (t < 6.0f) {
        inertial_accel_mps2 = 32.0f - cfg::G_MPS2;
    } else {
        inertial_accel_mps2 = -cfg::G_MPS2;
    }

    _velocity_mps += inertial_accel_mps2 * dt;
    _altitude_m += _velocity_mps * dt;
    if (_altitude_m < 0.0f) {
        _altitude_m = 0.0f;
        _velocity_mps = 0.0f;
    }

    out.timestamp_us = now;

    out.imu.valid = true;
    out.imu.timestamp_us = now;
    // Accelerometer proper acceleration. At rest this reads +1 g on world/body Z.
    out.imu.accel_mps2 = Vec3{0.04f * sinf(t), 0.03f * cosf(0.6f*t), inertial_accel_mps2 + cfg::G_MPS2};
    out.imu.gyro_radps = Vec3{0.002f * sinf(2.0f*t), 0.001f * cosf(1.3f*t), 0.004f};

    out.baro.valid = true;
    out.baro.timestamp_us = now;
    out.baro.altitude_m = _altitude_m + 0.8f * sinf(8.0f*t);
    out.baro.pressure_pa = 101325.0f * powf(1.0f - out.baro.altitude_m / 44330.0f, 5.255f);
    out.baro.temperature_c = 20.0f;

    const bool gpsTick = (_lastGps_us == 0) || (now - _lastGps_us >= 200000); // 5 Hz
    out.gps.valid = gpsTick;
    out.gps.fix = gpsTick;
    out.gps.sats = gpsTick ? 8 : 0;
    out.gps.timestamp_us = now;
    out.gps.latitude_deg = 42.3868;
    out.gps.longitude_deg = -72.5301;
    out.gps.altitude_m = _altitude_m + 2.0f * sinf(1.7f*t);
    out.gps.vertical_velocity_mps = _velocity_mps + 0.25f * sinf(3.0f*t);
    if (gpsTick) _lastGps_us = now;

    return true;
}
