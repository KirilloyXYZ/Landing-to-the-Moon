#pragma once

#include "math/MathUtils.hpp"
#include "math/Vector3.hpp"
#include "physics/RigidBodyState.hpp"
#include "vehicle/LanderApi.hpp"

namespace lunar::control {

struct GimbalCommand {
    double mainThrustN = 0.0;
    double thetaRad = 0.0;
    double phiRad = 0.0;
};

struct GimbalControllerConfig {
    double minForceNorm = 1.0e-9;
    double maxCommandedGimbalAngle = math::degToRad(1.0);
};

class GimbalController {
public:
    explicit GimbalController(GimbalControllerConfig config = {});

    GimbalCommand computeCommand(
        const math::Vector3& desiredForceWorld,
        const physics::RigidBodyState& state,
        const vehicle::LanderApi& lander) const;

private:
    GimbalControllerConfig mConfig;
};

} // namespace lunar::control
