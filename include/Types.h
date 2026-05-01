#pragma once

#include <Arduino.h>
#include "Math3D.h"

enum class FlightPhase : uint8_t {
    Boot = 0,
    PadIdle,
    Boost,
    Coast,
    AirbrakeActive,
    Descent,
    Landed,
    Fault
};

inline const char* phaseName(FlightPhase p) {
    switch (p) {
        case FlightPhase::Boot: return "BOOT";
        case FlightPhase::PadIdle: return "PAD_IDLE";
        case FlightPhase::Boost: return "BOOST";
        case FlightPhase::Coast: return "COAST";
        case FlightPhase::AirbrakeActive: return "AIRBRAKE_ACTIVE";
        case FlightPhase::Descent: return "DESCENT";
        case FlightPhase::Landed: return "LANDED";
        case FlightPhase::Fault: return "FAULT";
        default: return "UNKNOWN";
    }
}

struct ImuSample {
    bool valid = false;
    Vec3 accel_mps2;      // accelerometer proper acceleration, body frame
    Vec3 gyro_radps;      // angular rate, body frame
    uint32_t timestamp_us = 0;
};

struct BaroSample {
    bool valid = false;
    float altitude_m = 0.0f;     // absolute MSL or sensor-relative altitude; Navigation subtracts launch reference
    float pressure_pa = 0.0f;
    float temperature_c = 0.0f;
    uint32_t timestamp_us = 0;
};

struct GpsSample {
    bool valid = false;
    bool fix = false;
    uint8_t sats = 0;
    double latitude_deg = 0.0;
    double longitude_deg = 0.0;
    float altitude_m = 0.0f;           // absolute altitude; Navigation subtracts launch reference
    float vertical_velocity_mps = 0.0f;
    uint32_t timestamp_us = 0;
};

struct SensorFrame {
    uint32_t timestamp_us = 0;
    ImuSample imu;
    BaroSample baro;
    GpsSample gps;
};

struct NavigationUpdateFlags {
    bool used_baro_altitude = false;
    bool used_gps_altitude = false;
    bool used_gps_velocity = false;
    bool transonic_baro_lockout = false;
    bool gravity_correction_used = false;
};

struct EstimatedState {
    uint32_t timestamp_us = 0;
    FlightPhase phase = FlightPhase::Boot;

    Quaternion q_body_to_world;
    EulerAnglesRad euler_rad;

    float altitude_m = 0.0f;           // AGL relative to launch reference
    float vertical_velocity_mps = 0.0f;
    float vertical_accel_mps2 = 0.0f;
    float energy_j = 0.0f;

    NavigationUpdateFlags nav_flags;
};

struct ControlOutput {
    float target_energy_j = 0.0f;
    float current_energy_j = 0.0f;
    float energy_error_j = 0.0f;
    float commanded_force_n = 0.0f;
    float deployment = 0.0f; // 0..1
    bool enabled = false;
};
