#pragma once

#include "Types.h"
#include "AttitudeEstimator.h"
#include "VerticalKalman.h"
#include "Config.h"

class NavigationSystem {
public:
    void begin();
    void resetLaunchReference();
    bool update(const SensorFrame& frame, float dt_s, bool allowGroundGravityCorrection, FlightPhase phase);

    const EstimatedState& state() const { return _state; }
    bool launchReferenceReady() const { return _launchRefReady; }

private:
    bool updateLaunchReference(const SensorFrame& frame);
    float relativeBaroAltitude(const BaroSample& baro) const;
    float relativeGpsAltitude(const GpsSample& gps) const;
    bool transsonicBaroLockout(float verticalVelocity_mps) const;

    AttitudeEstimator _attitude;
    VerticalKalman _vertical;
    EstimatedState _state;

    bool _launchRefReady = false;
    bool _baroRefReady = false;
    bool _gpsRefReady = false;
    float _launchBaroAltitude_m = 0.0f;
    float _launchGpsAltitude_m = 0.0f;
};
