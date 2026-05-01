#include "SdDataLogger.h"
#include "Logger.h"

bool SdDataLogger::begin(const char* csvPath) {
    _file = SD.open(csvPath, FILE_WRITE);
    _ready = static_cast<bool>(_file);

    if (!_ready) {
        LOGW("datalog", "failed to open CSV log: %s", csvPath);
        return false;
    }

    _file.println(
        "t_ms,phase,"
        "q_w,q_x,q_y,q_z,roll_rad,pitch_rad,yaw_rad,"
        "alt_m,vel_mps,accel_vertical_mps2,"
        "baro_valid,baro_alt_m,gps_fix,gps_sats,gps_alt_m,gps_vvel_mps,"
        "used_baro,used_gps_alt,used_gps_vel,transonic_lockout,gravity_correction,"
        "energy_j,target_energy_j,energy_error_j,airbrake_force_n,airbrake_deployment"
    );
    _file.flush();
    LOGI("datalog", "CSV logger ready: %s", csvPath);
    return true;
}

void SdDataLogger::logFrame(const SensorFrame& frame, const EstimatedState& s, const ControlOutput& c) {
    if (!_ready) return;

    _file.print(millis()); _file.print(',');
    _file.print(phaseName(s.phase)); _file.print(',');

    _file.print(s.q_body_to_world.w, 6); _file.print(',');
    _file.print(s.q_body_to_world.x, 6); _file.print(',');
    _file.print(s.q_body_to_world.y, 6); _file.print(',');
    _file.print(s.q_body_to_world.z, 6); _file.print(',');
    _file.print(s.euler_rad.roll, 6); _file.print(',');
    _file.print(s.euler_rad.pitch, 6); _file.print(',');
    _file.print(s.euler_rad.yaw, 6); _file.print(',');

    _file.print(s.altitude_m, 3); _file.print(',');
    _file.print(s.vertical_velocity_mps, 3); _file.print(',');
    _file.print(s.vertical_accel_mps2, 3); _file.print(',');

    _file.print(frame.baro.valid ? 1 : 0); _file.print(',');
    _file.print(frame.baro.altitude_m, 3); _file.print(',');
    _file.print((frame.gps.valid && frame.gps.fix) ? 1 : 0); _file.print(',');
    _file.print(frame.gps.sats); _file.print(',');
    _file.print(frame.gps.altitude_m, 3); _file.print(',');
    _file.print(frame.gps.vertical_velocity_mps, 3); _file.print(',');

    _file.print(s.nav_flags.used_baro_altitude ? 1 : 0); _file.print(',');
    _file.print(s.nav_flags.used_gps_altitude ? 1 : 0); _file.print(',');
    _file.print(s.nav_flags.used_gps_velocity ? 1 : 0); _file.print(',');
    _file.print(s.nav_flags.transonic_baro_lockout ? 1 : 0); _file.print(',');
    _file.print(s.nav_flags.gravity_correction_used ? 1 : 0); _file.print(',');

    _file.print(s.energy_j, 2); _file.print(',');
    _file.print(c.target_energy_j, 2); _file.print(',');
    _file.print(c.energy_error_j, 2); _file.print(',');
    _file.print(c.commanded_force_n, 3); _file.print(',');
    _file.println(c.deployment, 4);

    _rowsSinceFlush++;
    if (_rowsSinceFlush >= 25) {
        flush();
    }
}

void SdDataLogger::flush() {
    if (_ready) {
        _file.flush();
        _rowsSinceFlush = 0;
    }
}
