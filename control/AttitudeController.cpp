#include "control/AttitudeController.hpp"

#include <algorithm>
#include <cmath>

namespace lunar::control {
namespace {

math::Vector3 clampMagnitude(const math::Vector3& value, double maxMagnitude) {
    if (maxMagnitude <= 0.0) {
        return math::Vector3::zero();
    }

    const double magnitude = value.norm();
    if (magnitude <= maxMagnitude || magnitude <= 1.0e-12) {
        return value;
    }

    return value * (maxMagnitude / magnitude);
}

math::Vector3 quaternionErrorRotationVectorBody(
    const math::Quaternion& currentBodyToWorld,
    const math::Quaternion& desiredBodyToWorld) {
    math::Quaternion error =
        currentBodyToWorld.normalized().conjugate() *
        desiredBodyToWorld.normalized();

    if (error.w < 0.0) {
        error *= -1.0;
    }

    const math::Vector3 vector = error.vectorPart();
    const double vectorNorm = vector.norm();
    if (vectorNorm <= 1.0e-12) {
        return math::Vector3::zero();
    }

    const double angle = 2.0 * std::atan2(vectorNorm, error.w);
    return (angle / vectorNorm) * vector;
}

} // namespace

AttitudeController::AttitudeController(AttitudeControllerConfig config)
    : mConfig(config) {}

math::Vector3 AttitudeController::desiredTorqueBody(
    const physics::RigidBodyState& state,
    const math::Quaternion& desiredAttitudeBodyToWorld,
    const math::Vector3& desiredAngularRateBody) const {

    const math::Vector3 attitudeErrorBody = clampMagnitude(
        quaternionErrorRotationVectorBody(
            state.orientationBodyToWorld,
            desiredAttitudeBodyToWorld),
        mConfig.maxAttitudeErrorRad);
    const math::Vector3 desiredRateBody = clampMagnitude(
        desiredAngularRateBody,
        mConfig.maxDesiredAngularRateRadPerSec);

    math::Vector3 torque;
    torque.x =
        mConfig.tiltProportionalGain * attitudeErrorBody.x +
        mConfig.angularRateDampingGain * (desiredRateBody.x - state.angularVelocityBody.x);
    torque.z =
        mConfig.tiltProportionalGain * attitudeErrorBody.z +
        mConfig.angularRateDampingGain * (desiredRateBody.z - state.angularVelocityBody.z);
    torque.y =
        mConfig.yawProportionalGain * attitudeErrorBody.y +
        mConfig.yawRateDampingGain * (desiredRateBody.y - state.angularVelocityBody.y);
    return torque;
}

} // namespace lunar::control
