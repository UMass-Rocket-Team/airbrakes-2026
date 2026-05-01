#include <Arduino.h>
#include <SD.h>

#include "Config.h"
#include "Logger.h"
#include "SensorProvider.h"
#include "NavigationSystem.h"
#include "EnergyAirbrakeController.h"
#include "AirbrakeActuator.h"
#include "SdDataLogger.h"

#if __has_include(<CrashReport.h>)
#include <CrashReport.h>
#endif

namespace {

#if defined(ARDUINO) && !defined(UNIT_TEST_NATIVE)
MockSensorProvider g_mockSensors;
ArduinoSensorProvider g_hwSensors;
SensorProvider* g_sensors = cfg::USE_MOCK_SENSORS
    ? static_cast<SensorProvider*>(&g_mockSensors)
    : static_cast<SensorProvider*>(&g_hwSensors);
#endif

NavigationSystem g_nav;
EnergyAirbrakeController g_controller;
AirbrakeActuator g_airbrakes;
SdDataLogger g_dataLogger;

FlightPhase g_phase = FlightPhase::Boot;
ControlOutput g_lastControl;
SensorFrame g_lastFrame;

uint32_t g_lastNav_us = 0;
uint32_t g_lastControl_us = 0;
uint32_t g_lastDatalog_us = 0;
uint32_t g_lastFlush_us = 0;
uint32_t g_launch_ms = 0;

void transitionTo(FlightPhase next) {
    if (next == g_phase) return;
    LOGI("state", "phase transition: %s -> %s", phaseName(g_phase), phaseName(next));
    g_phase = next;
}

void updateFlightPhase(const EstimatedState& s) {
    switch (g_phase) {
        case FlightPhase::Boot:
            transitionTo(FlightPhase::PadIdle);
            break;

        case FlightPhase::PadIdle:
            if (s.vertical_accel_mps2 > cfg::LAUNCH_ACCEL_THRESHOLD_MPS2 ||
                s.vertical_velocity_mps > cfg::LAUNCH_VELOCITY_THRESHOLD_MPS) {
                g_launch_ms = millis();
                transitionTo(FlightPhase::Boost);
            }
            break;

        case FlightPhase::Boost:
            if ((millis() - g_launch_ms) > cfg::MIN_BOOST_TIME_MS &&
                s.vertical_accel_mps2 < cfg::BOOST_ACCEL_END_THRESHOLD_MPS2) {
                transitionTo(FlightPhase::Coast);
            }
            break;

        case FlightPhase::Coast:
            if (g_lastControl.enabled && g_lastControl.deployment > 0.02f) {
                transitionTo(FlightPhase::AirbrakeActive);
            } else if (s.vertical_velocity_mps < cfg::DESCENT_VELOCITY_THRESHOLD_MPS) {
                transitionTo(FlightPhase::Descent);
            }
            break;

        case FlightPhase::AirbrakeActive:
            if (s.vertical_velocity_mps < cfg::DESCENT_VELOCITY_THRESHOLD_MPS) {
                g_airbrakes.writeDeployment(0.0f);
                transitionTo(FlightPhase::Descent);
            } else if (!g_lastControl.enabled) {
                transitionTo(FlightPhase::Coast);
            }
            break;

        case FlightPhase::Descent:
            g_airbrakes.writeDeployment(0.0f);
            if (fabsf(s.vertical_velocity_mps) < 1.0f && s.altitude_m < 5.0f) {
                transitionTo(FlightPhase::Landed);
            }
            break;

        case FlightPhase::Landed:
            g_airbrakes.writeDeployment(0.0f);
            break;

        case FlightPhase::Fault:
        default:
            g_airbrakes.writeDeployment(0.0f);
            break;
    }
}

void setupLogging() {
    Serial.begin(115200);
    const uint32_t start = millis();
    while (!Serial && millis() - start < 1500) {
        delay(10);
    }

    Logger::instance().begin(&Serial, cfg::SD_CS_PIN, cfg::SYSTEM_LOG_PATH);

#if __has_include(<CrashReport.h>)
    if (CrashReport) {
        LOGW("boot", "previous crash report follows");
        Serial.print(CrashReport);
    }
#endif
}

} // namespace

void setup() {
    setupLogging();

    LOGI("boot", "hyperion minimal rocket firmware booting");
    LOGI("boot", "build=%s %s", __DATE__, __TIME__);

    if (Logger::instance().sdReady()) {
        g_dataLogger.begin(cfg::FLIGHT_CSV_PATH);
    }

#if defined(ARDUINO) && !defined(UNIT_TEST_NATIVE)
    if (!g_sensors->begin()) {
        LOGE("boot", "sensor provider failed to initialize");
        if (!cfg::USE_MOCK_SENSORS) {
            transitionTo(FlightPhase::Fault);
        }
    }
#else
    LOGE("boot", "unsupported non-Arduino build target for firmware main");
#endif

    g_nav.begin();
    g_controller.begin();
    g_airbrakes.begin();

    const uint32_t now = micros();
    g_lastNav_us = now;
    g_lastControl_us = now;
    g_lastDatalog_us = now;
    g_lastFlush_us = now;

    transitionTo(FlightPhase::PadIdle);
}

void loop() {
#if defined(ARDUINO) && !defined(UNIT_TEST_NATIVE)
    const uint32_t now = micros();

    if (static_cast<uint32_t>(now - g_lastNav_us) >= cfg::NAVIGATION_PERIOD_US) {
        const float dt = static_cast<float>(now - g_lastNav_us) * 1.0e-6f;
        g_lastNav_us = now;

        if (g_sensors->read(g_lastFrame)) {
            const bool allowGroundGravityCorrection = (g_phase == FlightPhase::PadIdle || g_phase == FlightPhase::Boot);
            const bool navOk = g_nav.update(g_lastFrame, dt, allowGroundGravityCorrection, g_phase);
            if (!navOk) {
                LOGW("nav", "navigation update skipped due to invalid IMU sample");
            }
        } else {
            LOGW("sensors", "sensor read failed");
        }
    }

    if (static_cast<uint32_t>(now - g_lastControl_us) >= cfg::CONTROL_PERIOD_US) {
        const float dt = static_cast<float>(now - g_lastControl_us) * 1.0e-6f;
        g_lastControl_us = now;

        const EstimatedState& s = g_nav.state();
        g_lastControl = g_controller.update(s, dt);
        updateFlightPhase(s);

        if (g_phase == FlightPhase::AirbrakeActive || g_phase == FlightPhase::Coast) {
            g_airbrakes.writeDeployment(g_lastControl.deployment);
        } else {
            g_airbrakes.writeDeployment(0.0f);
        }
    }

    if (static_cast<uint32_t>(now - g_lastDatalog_us) >= cfg::DATALOG_PERIOD_US) {
        g_lastDatalog_us = now;
        EstimatedState stateToLog = g_nav.state();
        stateToLog.phase = g_phase;
        g_dataLogger.logFrame(g_lastFrame, stateToLog, g_lastControl);
    }

    if (static_cast<uint32_t>(now - g_lastFlush_us) >= cfg::LOG_FLUSH_PERIOD_US) {
        g_lastFlush_us = now;
        Logger::instance().flush();
        g_dataLogger.flush();

        const EstimatedState& s = g_nav.state();
        LOGD("heartbeat", "phase=%s alt=%.1f vel=%.1f energy_err=%.1f deploy=%.2f baro=%u gpsv=%u trans=%u",
             phaseName(g_phase), s.altitude_m, s.vertical_velocity_mps,
             g_lastControl.energy_error_j, g_lastControl.deployment,
             s.nav_flags.used_baro_altitude ? 1 : 0,
             s.nav_flags.used_gps_velocity ? 1 : 0,
             s.nav_flags.transonic_baro_lockout ? 1 : 0);
    }
#endif
}
