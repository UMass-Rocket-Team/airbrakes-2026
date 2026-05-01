#include "EnergyAirbrakeController.h"
#include "Math3D.h"
#include "Logger.h"

void EnergyAirbrakeController::begin() {
    reset();
    LOGI("control", "energy airbrake controller initialized; target_apogee=%.1f m", cfg::TARGET_APOGEE_M);
}

void EnergyAirbrakeController::reset() {
    _integral = 0.0f;
    _prevError = 0.0f;
    _hasPrev = false;
}

ControlOutput EnergyAirbrakeController::update(const EstimatedState& state, float dt_s) {
    ControlOutput out;
    out.current_energy_j = state.energy_j;
    out.target_energy_j = cfg::ROCKET_MASS_KG * cfg::G_MPS2 * cfg::TARGET_APOGEE_M;
    out.energy_error_j = out.current_energy_j - out.target_energy_j;

    const bool phaseAllowsControl = (state.phase == FlightPhase::Coast || state.phase == FlightPhase::AirbrakeActive);
    const bool movingFastEnough = state.vertical_velocity_mps > cfg::AIRBRAKE_MIN_CONTROL_VELOCITY_MPS;
    const bool aboveTargetEnergy = out.energy_error_j > 0.0f;

    out.enabled = phaseAllowsControl && movingFastEnough && aboveTargetEnergy;
    if (!out.enabled || dt_s <= 0.0f) {
        // Do not wind up the integral when brakes should not be active.
        _integral *= 0.98f;
        _hasPrev = false;
        return out;
    }

    _integral += out.energy_error_j * dt_s;
    _integral = clampf(_integral, -cfg::AIRBRAKE_INTEGRAL_LIMIT_J_S, cfg::AIRBRAKE_INTEGRAL_LIMIT_J_S);

    float derivative = 0.0f;
    if (_hasPrev) {
        derivative = (out.energy_error_j - _prevError) / dt_s;
    }
    _prevError = out.energy_error_j;
    _hasPrev = true;

    float force = cfg::AIRBRAKE_KP * out.energy_error_j
                + cfg::AIRBRAKE_KI * _integral
                + cfg::AIRBRAKE_KD * derivative;

    force = clampf(force, 0.0f, cfg::AIRBRAKE_MAX_FORCE_N);
    out.commanded_force_n = force;
    out.deployment = clampf(force / cfg::AIRBRAKE_MAX_FORCE_N, 0.0f, 1.0f);
    return out;
}
