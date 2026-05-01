#include "SensorProvider.h"
#include "Logger.h"

bool ArduinoSensorProvider::begin() {
    // Replace this skeleton with actual IMU/barometer/GPS driver initialization.
    // Keep this class as the only hardware-specific layer so Navigation/Control remain testable.
    LOGW("sensors", "ArduinoSensorProvider is a skeleton; set cfg::USE_MOCK_SENSORS=true or add hardware drivers");
    return false;
}

bool ArduinoSensorProvider::read(SensorFrame& out) {
    out.timestamp_us = micros();
    out.imu.valid = false;
    out.baro.valid = false;
    out.gps.valid = false;
    return false;
}
