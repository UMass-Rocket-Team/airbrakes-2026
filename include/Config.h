#pragma once

#include <Arduino.h>

namespace cfg {

// ---------- Build behavior ----------
// 1 = run with deterministic synthetic sensor data so the firmware can be tested
//     before hardware drivers are connected.
// 0 = use ArduinoSensorProvider skeleton in src/ArduinoSensorProvider.cpp.
constexpr bool USE_MOCK_SENSORS = true;

// ---------- Physical constants ----------
constexpr float G_MPS2 = 9.80665f;

// ---------- Scheduler rates ----------
constexpr uint32_t NAVIGATION_PERIOD_US = 10000;   // 100 Hz
constexpr uint32_t CONTROL_PERIOD_US    = 20000;   // 50 Hz
constexpr uint32_t DATALOG_PERIOD_US    = 40000;   // 25 Hz
constexpr uint32_t LOG_FLUSH_PERIOD_US  = 1000000; // 1 Hz

// ---------- SD / logging ----------
constexpr uint8_t SD_CS_PIN = 10;
constexpr const char* LOG_DIR = "/logs";
constexpr const char* SYSTEM_LOG_PATH = "/logs/system.log";
constexpr const char* FLIGHT_CSV_PATH = "/logs/flight.csv";
constexpr size_t SYSTEM_LOG_RAM_BUFFER_BYTES = 16384;

// ---------- Navigation ----------
constexpr float TRANSONIC_BARO_LOCKOUT_MIN_MPS = 250.0f; // ~Mach 0.73 at sea level
constexpr float TRANSONIC_BARO_LOCKOUT_MAX_MPS = 420.0f; // ~Mach 1.22 at sea level
constexpr float ACCEL_GRAVITY_CORRECTION_MIN_G = 0.75f;
constexpr float ACCEL_GRAVITY_CORRECTION_MAX_G = 1.25f;
constexpr float ATTITUDE_GRAVITY_KP = 2.0f;
constexpr float VERTICAL_ACCEL_PROCESS_NOISE = 10.0f; // (m/s^2)^2 process variance scale
constexpr float BARO_ALTITUDE_NOISE_M = 2.5f;
constexpr float GPS_ALTITUDE_NOISE_M = 8.0f;
constexpr float GPS_VELOCITY_NOISE_MPS = 1.5f;
constexpr uint8_t MIN_GPS_SATS = 5;

// ---------- Flight event thresholds ----------
constexpr float LAUNCH_ACCEL_THRESHOLD_MPS2 = 18.0f;
constexpr float LAUNCH_VELOCITY_THRESHOLD_MPS = 12.0f;
constexpr float BOOST_ACCEL_END_THRESHOLD_MPS2 = 2.0f;
constexpr uint32_t MIN_BOOST_TIME_MS = 500;
constexpr float DESCENT_VELOCITY_THRESHOLD_MPS = -8.0f;

// ---------- Airbrake control ----------
constexpr float ROCKET_MASS_KG = 16.0f;
constexpr float TARGET_APOGEE_M = 3000.0f;
constexpr float AIRBRAKE_MAX_FORCE_N = 180.0f;
constexpr float AIRBRAKE_MIN_CONTROL_VELOCITY_MPS = 35.0f;

// PID acts on energy error in Joules. Keep gains small.
constexpr float AIRBRAKE_KP = 0.0020f;
constexpr float AIRBRAKE_KI = 0.00002f;
constexpr float AIRBRAKE_KD = 0.00010f;
constexpr float AIRBRAKE_INTEGRAL_LIMIT_J_S = 50000.0f;

// ---------- Servo airbrake actuator ----------
constexpr bool ENABLE_AIRBRAKE_SERVO = true;
constexpr uint8_t AIRBRAKE_SERVO_PIN = 9;
constexpr int AIRBRAKE_SERVO_RETRACTED_DEG = 20;
constexpr int AIRBRAKE_SERVO_DEPLOYED_DEG = 120;

} // namespace cfg
