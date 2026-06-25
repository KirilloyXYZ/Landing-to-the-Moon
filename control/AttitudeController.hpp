#pragma once

#include "math/MathUtils.hpp"
#include "math/Quaternion.hpp"
#include "math/Vector3.hpp"
#include "physics/RigidBodyState.hpp"

namespace lunar::control {

struct AttitudeControllerConfig {
    double tiltProportionalGain = 1200.0;
    double yawProportionalGain = 350.0;
    double angularRateDampingGain = 1800.0;
    double yawRateDampingGain = 1200.0;
    double maxAttitudeErrorRad = math::degToRad(12.0);
    double maxDesiredAngularRateRadPerSec = math::degToRad(6.0);
};

class AttitudeController {
public:
    explicit AttitudeController(AttitudeControllerConfig config = {});

    math::Vector3 desiredTorqueBody(
        const physics::RigidBodyState& state,
        const math::Quaternion& desiredAttitudeBodyToWorld,
        const math::Vector3& desiredAngularRateBody = math::Vector3::zero()) const;

private:
    AttitudeControllerConfig mConfig;
};

} // namespace lunar::control
