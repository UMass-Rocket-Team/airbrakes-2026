# Hyperion Minimal Rocket Firmware

Minimal PlatformIO/Arduino rocket firmware scaffold with the requested systems:

- **Navigation**
  - Quaternion attitude estimate.
  - Gravity correction while sitting on the pad.
  - Gyro-only propagation during flight.
  - 2-state vertical Kalman filter for altitude and velocity.
  - Vertical acceleration input from IMU.
  - Barometric altitude update.
  - GPS altitude and vertical-velocity updates.
  - Barometer lockout when vertical speed is near transonic speeds.

- **Control**
  - Energy-based airbrake controller.
  - Current energy: `m*g*h + 0.5*m*v^2`.
  - Target energy: `m*g*target_apogee`.
  - PID output mapped to requested airbrake force and servo deployment.

- **Logging**
  - Centralized system logger.
  - Logs to Serial, a fixed RAM string buffer, and `/logs/system.log` on SD.
  - Flight CSV datalogging to `/logs/flight.csv` on SD.

## Project layout

```text
hyperion_minimal_firmware/
├── platformio.ini
├── include/
│   ├── AirbrakeActuator.h
│   ├── AttitudeEstimator.h
│   ├── Config.h
│   ├── EnergyAirbrakeController.h
│   ├── Logger.h
│   ├── Math3D.h
│   ├── NavigationSystem.h
│   ├── SdDataLogger.h
│   ├── SensorProvider.h
│   ├── Types.h
│   └── VerticalKalman.h
└── src/
    ├── AirbrakeActuator.cpp
    ├── ArduinoSensorProvider.cpp
    ├── AttitudeEstimator.cpp
    ├── EnergyAirbrakeController.cpp
    ├── Logger.cpp
    ├── MockSensorProvider.cpp
    ├── NavigationSystem.cpp
    ├── SdDataLogger.cpp
    ├── VerticalKalman.cpp
    └── main.cpp
```

## Build

Default target is Teensy 4.1.

```bash
pio run
```

Upload:

```bash
pio run -t upload
```

Open serial monitor:

```bash
pio device monitor -b 115200
```

## Configuration

Edit `include/Config.h`.

Important values:

```cpp
constexpr bool USE_MOCK_SENSORS = true;
constexpr uint8_t SD_CS_PIN = 10;
constexpr float ROCKET_MASS_KG = 16.0f;
constexpr float TARGET_APOGEE_M = 3000.0f;
constexpr float AIRBRAKE_MAX_FORCE_N = 180.0f;
constexpr float TRANSONIC_BARO_LOCKOUT_MIN_MPS = 250.0f;
constexpr float TRANSONIC_BARO_LOCKOUT_MAX_MPS = 420.0f;
```

Set `USE_MOCK_SENSORS = true` for bench testing without real sensors. Set it to `false` after implementing the hardware sensor code in `src/ArduinoSensorProvider.cpp`.

## Hardware integration points

Only one file is intended to become hardware-specific:

```text
src/ArduinoSensorProvider.cpp
```

Replace the skeleton with your board's actual IMU, barometer, and GPS drivers. Keep the rest of the system independent of hardware drivers.

Expected sensor conventions:

- IMU acceleration is in **m/s²**, body frame.
- IMU acceleration should be **proper acceleration**. At rest, the vertical axis should read about `+9.81 m/s²` if the rocket body Z axis points upward.
- Gyro is in **rad/s**, body frame.
- Barometer altitude can be absolute MSL or sensor-relative; navigation subtracts the launch reference.
- GPS altitude can be absolute MSL; navigation subtracts the launch reference.
- GPS vertical velocity is in **m/s**, positive upward.

## Barometer transonic lockout

`NavigationSystem` checks the current vertical speed estimate. If the absolute vertical speed is between:

```cpp
TRANSONIC_BARO_LOCKOUT_MIN_MPS
TRANSONIC_BARO_LOCKOUT_MAX_MPS
```

then barometer measurements are ignored. GPS velocity/altitude and IMU acceleration are still used.

## Logs written to SD

The firmware creates:

```text
/logs/system.log
/logs/flight.csv
```

`system.log` contains centralized diagnostic messages:

```csv
time_ms,level,component,message
```

`flight.csv` contains navigation, control, sensor validity, and estimator gating fields:

```csv
t_ms,phase,q_w,q_x,q_y,q_z,roll_rad,pitch_rad,yaw_rad,alt_m,vel_mps,...
```

## Flight-state behavior

The included state machine is intentionally simple:

```text
BOOT -> PAD_IDLE -> BOOST -> COAST -> AIRBRAKE_ACTIVE -> DESCENT -> LANDED
```

Transitions are based on vertical acceleration, vertical velocity, and airbrake activity. Tune thresholds in `Config.h` for the real vehicle.

## Safety notes

This is a minimal scaffold, not a flight-qualified system. Before any real flight, add:

- Sensor saturation checks.
- Sensor timestamp age checks.
- Ground calibration averaging for gyro bias and launch altitude.
- More robust launch/apogee/landing detection.
- Servo current/fault monitoring.
- Watchdog handling.
- Brownout handling.
- Redundant logging close/flush strategy.
- Hardware-in-the-loop tests.
- Recovery deployment logic if this firmware will control deployment events.

