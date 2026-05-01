#include "NavigationSystem.h"
#include "Logger.h"
#include <math.h>

void NavigationSystem::begin() {
    _attitude.reset();
    _vertical.reset();
    resetLaunchReference();
    _state = EstimatedState{};
    LOGI("nav", "navigation system initialized");
}

void NavigationSystem::resetLaunchReference() {
    _launchRefReady = false;
    _baroRefReady = false;
    _gpsRefReady = false;
    _launchBaroAltitude_m = 0.0f;
    _launchGpsAltitude_m = 0.0f;
}

bool NavigationSystem::updateLaunchReference(const SensorFrame& frame) {
    if (!_baroRefReady && frame.baro.valid) {
        _launchBaroAltitude_m = frame.baro.altitude_m;
        _baroRefReady = true;
        LOGI("nav", "baro launch reference set: %.2f m", _launchBaroAltitude_m);
    }

    if (!_gpsRefReady && frame.gps.valid && frame.gps.fix && frame.gps.sats >= cfg::MIN_GPS_SATS) {
        _launchGpsAltitude_m = frame.gps.altitude_m;
        _gpsRefReady = true;
        LOGI("nav", "GPS launch reference set: %.2f m", _launchGpsAltitude_m);
    }

    _launchRefReady = _baroRefReady || _gpsRefReady;
    return _launchRefReady;
}

float NavigationSystem::relativeBaroAltitude(const BaroSample& baro) const {
    return _baroRefReady ? (baro.altitude_m - _launchBaroAltitude_m) : baro.altitude_m;
}

float NavigationSystem::relativeGpsAltitude(const GpsSample& gps) const {
    return _gpsRefReady ? (gps.altitude_m - _launchGpsAltitude_m) : gps.altitude_m;
}

bool NavigationSystem::transsonicBaroLockout(float verticalVelocity_mps) const {
    const float speed = fabsf(verticalVelocity_mps);
    return speed >= cfg::TRANSONIC_BARO_LOCKOUT_MIN_MPS && speed <= cfg::TRANSONIC_BARO_LOCKOUT_MAX_MPS;
}

bool NavigationSystem::update(const SensorFrame& frame, float dt_s, bool allowGroundGravityCorrection, FlightPhase phase) {
    updateLaunchReference(frame);

    _state.timestamp_us = frame.timestamp_us;
    _state.phase = phase;
    _state.nav_flags = NavigationUpdateFlags{};

    _attitude.update(frame.imu, dt_s, allowGroundGravityCorrection, _state.nav_flags);
    _state.q_body_to_world = _attitude.quaternion();
    _state.euler_rad = _attitude.euler();

    float verticalAccel = 0.0f;
    if (frame.imu.valid) {
        const Vec3 accelWorld = _state.q_body_to_world.rotate(frame.imu.accel_mps2);
        // Accelerometer proper acceleration includes +1 g while static. Subtract gravity to get inertial vertical acceleration.
        verticalAccel = accelWorld.z - cfg::G_MPS2;
    }
    _state.vertical_accel_mps2 = verticalAccel;

    _vertical.predict(verticalAccel, dt_s);

    const bool transonicLockout = transsonicBaroLockout(_vertical.velocity());
    _state.nav_flags.transonic_baro_lockout = transonicLockout;

    if (frame.baro.valid && _baroRefReady && !transonicLockout) {
        _vertical.updateAltitude(relativeBaroAltitude(frame.baro), cfg::BARO_ALTITUDE_NOISE_M);
        _state.nav_flags.used_baro_altitude = true;
    }

    if (frame.gps.valid && frame.gps.fix && frame.gps.sats >= cfg::MIN_GPS_SATS) {
        if (_gpsRefReady) {
            _vertical.updateAltitude(relativeGpsAltitude(frame.gps), cfg::GPS_ALTITUDE_NOISE_M);
            _state.nav_flags.used_gps_altitude = true;
        }
        _vertical.updateVelocity(frame.gps.vertical_velocity_mps, cfg::GPS_VELOCITY_NOISE_MPS);
        _state.nav_flags.used_gps_velocity = true;
    }

    _state.altitude_m = _vertical.altitude();
    _state.vertical_velocity_mps = _vertical.velocity();
    _state.energy_j = cfg::ROCKET_MASS_KG * cfg::G_MPS2 * _state.altitude_m
                    + 0.5f * cfg::ROCKET_MASS_KG * _state.vertical_velocity_mps * _state.vertical_velocity_mps;

    return frame.imu.valid;
}
