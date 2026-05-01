#include "AirbrakeActuator.h"
#include "Logger.h"
#include "Math3D.h"

#if defined(ARDUINO) && !defined(UNIT_TEST_NATIVE)
#include <Servo.h>
static Servo g_airbrakeServo;
#endif

bool AirbrakeActuator::begin() {
#if defined(ARDUINO) && !defined(UNIT_TEST_NATIVE)
    if constexpr (cfg::ENABLE_AIRBRAKE_SERVO) {
        g_airbrakeServo.attach(cfg::AIRBRAKE_SERVO_PIN);
        writeDeployment(0.0f);
        LOGI("actuator", "airbrake servo attached on pin %u", cfg::AIRBRAKE_SERVO_PIN);
        return true;
    }
#endif
    LOGW("actuator", "airbrake servo output disabled");
    return false;
}

void AirbrakeActuator::writeDeployment(float deployment01) {
    _lastDeployment = clampf(deployment01, 0.0f, 1.0f);
#if defined(ARDUINO) && !defined(UNIT_TEST_NATIVE)
    if constexpr (cfg::ENABLE_AIRBRAKE_SERVO) {
        const int angle = static_cast<int>(cfg::AIRBRAKE_SERVO_RETRACTED_DEG
            + _lastDeployment * (cfg::AIRBRAKE_SERVO_DEPLOYED_DEG - cfg::AIRBRAKE_SERVO_RETRACTED_DEG));
        g_airbrakeServo.write(angle);
    }
#endif
}
