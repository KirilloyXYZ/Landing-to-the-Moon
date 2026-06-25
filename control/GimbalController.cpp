#include "control/GimbalController.hpp"

#include <cmath>

namespace lunar::control {

GimbalController::GimbalController(GimbalControllerConfig config)
    : mConfig(config) {}

GimbalCommand GimbalController::computeCommand(
    const math::Vector3& desiredForceWorld,
    const physics::RigidBodyState& state,
    const vehicle::LanderApi& lander) const {

    GimbalCommand command;
    const physics::MainEngine& mainEngine = lander.mainEngine();

    const math::Vector3 desiredForceBody =
        state.orientationBodyToWorld.rotateWorldToBody(desiredForceWorld);
    const double desiredForceNorm = desiredForceBody.norm();
    if (desiredForceNorm <= mConfig.minForceNorm) {
        command.mainThrustN = mainEngine.minThrust();
        return command;
    }

    const math::Vector3 desiredDirectionBody = desiredForceBody / desiredForceNorm;
    const double engineLimit = mainEngine.maxGimbalAngle();
    const double controllerLimit = math::clamp(mConfig.maxCommandedGimbalAngle, 0.0, engineLimit);

    double theta = std::acos(math::clampUnit(desiredDirectionBody.y));
    const double phi = std::atan2(desiredDirectionBody.z, desiredDirectionBody.x);
    theta = math::clamp(theta, 0.0, controllerLimit);

    const math::Vector3 actualDirectionBody = lander.mainEngineThrustDirectionBody(theta, phi);

    const double projectedThrust = math::dot(desiredForceBody, actualDirectionBody);

    command.mainThrustN = lander.clampMainEngineThrustN(projectedThrust);
    command.thetaRad = theta;
    command.phiRad = phi;
    return command;
}

} // namespace lunar::control
