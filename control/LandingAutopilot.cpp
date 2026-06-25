#include "control/LandingAutopilot.hpp"

#include "math/Quaternion.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace lunar::control {
namespace {

LandingAutopilotConfig takeConfig(LandingAutopilotConfig& source) {
    LandingAutopilotConfig result;
    std::swap(result, source);
    return result;
}

double quaternionDot(const math::Quaternion& left, const math::Quaternion& right) {
    return left.w * right.w + left.x * right.x + left.y * right.y + left.z * right.z;
}

math::Quaternion sameHemisphere(
    const math::Quaternion& reference,
    const math::Quaternion& value) {
    math::Quaternion result = value.normalized();
    if (quaternionDot(reference, result) < 0.0) {
        result *= -1.0;
    }
    return result;
}

math::Quaternion rotateQuaternionToward(
    const math::Quaternion& fromRaw,
    const math::Quaternion& targetRaw,
    double maxAngleRad) {
    const math::Quaternion from = fromRaw.normalized();
    const math::Quaternion target = sameHemisphere(from, targetRaw);

    if (maxAngleRad <= 0.0) {
        return from;
    }

    math::Quaternion delta = (from.conjugate() * target).normalized();
    if (delta.w < 0.0) {
        delta *= -1.0;
    }

    const math::Vector3 vector = delta.vectorPart();
    const double vectorNorm = vector.norm();
    if (vectorNorm <= 1.0e-12) {
        return target;
    }

    const double angle = 2.0 * std::atan2(vectorNorm, delta.w);
    if (angle <= maxAngleRad) {
        return target;
    }

    const math::Vector3 axis = vector / vectorNorm;
    const math::Quaternion step = math::Quaternion::fromAxisAngle(axis, maxAngleRad);
    return (from * step).normalized();
}

} // namespace

LandingAutopilot::LandingAutopilot(LandingAutopilotConfig config)
    : mConfig(takeConfig(config)),
      mGuidance(mConfig.trajectoryTracker),
      mGimbalController(mConfig.gimbal),
      mAttitudeController(mConfig.attitude),
      mPulseModulator(mConfig.pulse) {}

void LandingAutopilot::reset() {
    mHasDesiredAttitudeCommand = false;
    mLastDesiredAttitudeCommandTime = 0.0;
    mDesiredAttitudeCommandBodyToWorld = math::Quaternion::identity();
}

physics::ActuatorCommand LandingAutopilot::computeControl(
    const physics::RigidBodyState& state,
    const vehicle::LanderApi& lander,
    const physics::Environment& environment,
    double time) const {
    physics::ActuatorCommand control = lander.zeroCommand();

    math::Vector3 desiredForceWorld;
    math::Quaternion desiredAttitudeBodyToWorld = math::Quaternion::identity();
    math::Vector3 desiredAngularRateBody = math::Vector3::zero();

    const GuidanceCommand guidance =
        mGuidance.guidanceCommand(state, environment, time);
    desiredForceWorld = guidance.desiredForceWorld;
    desiredAttitudeBodyToWorld =
        slewLimitedDesiredAttitude(guidance.desiredAttitudeBodyToWorld, time);
    desiredAngularRateBody = guidance.desiredAngularRateBody;

    const GimbalCommand gimbalCommand = mGimbalController.computeCommand(desiredForceWorld, state, lander);
    control.mainThrustN = gimbalCommand.mainThrustN;
    control.gimbalThetaRad = gimbalCommand.thetaRad;
    control.gimbalPhiRad = gimbalCommand.phiRad;

    const math::Vector3 mainTorqueBody = lander.mainEngineTorqueBody(control);
    const math::Vector3 attitudeTorqueBody = mAttitudeController.desiredTorqueBody(
        state,
        desiredAttitudeBodyToWorld,
        desiredAngularRateBody);
    const math::Vector3 desiredRcsTorqueBody = attitudeTorqueBody - mainTorqueBody;

    core::Sequence<double>* averageRcsCommands =
        mRcsAllocator.allocate(lander, desiredRcsTorqueBody);
    core::Sequence<double>* finalRcsCommands =
        mConfig.rcsMode == RcsControlMode::Pulse
            ? mPulseModulator.modulate(lander, averageRcsCommands, time)
            : averageRcsCommands;
    if (finalRcsCommands != averageRcsCommands) {
        core::DeleteSequence(averageRcsCommands);
    }
    core::ReplaceSequence(control.rcsThrustsN, finalRcsCommands);

    return control;
}

math::Quaternion LandingAutopilot::slewLimitedDesiredAttitude(
    const math::Quaternion& targetAttitudeBodyToWorld,
    double time) const {
    const double slewRate = mConfig.maxDesiredAttitudeSlewRateRadPerSec;
    const math::Quaternion target = targetAttitudeBodyToWorld.normalized();

    if (slewRate <= 0.0 || !mHasDesiredAttitudeCommand ||
        time <= mLastDesiredAttitudeCommandTime) {
        mDesiredAttitudeCommandBodyToWorld = target;
        mLastDesiredAttitudeCommandTime = time;
        mHasDesiredAttitudeCommand = true;
        return target;
    }

    const double dt = time - mLastDesiredAttitudeCommandTime;
    const double maxStep = std::max(0.0, slewRate * dt);
    mDesiredAttitudeCommandBodyToWorld = rotateQuaternionToward(
        mDesiredAttitudeCommandBodyToWorld,
        target,
        maxStep);
    mLastDesiredAttitudeCommandTime = time;
    return mDesiredAttitudeCommandBodyToWorld;
}

DescentPhase LandingAutopilot::currentPhase(
    const physics::RigidBodyState& state,
    const physics::Environment& environment,
    double time) const {
    return mGuidance.currentPhase(state, environment, time);
}

} // namespace lunar::control
