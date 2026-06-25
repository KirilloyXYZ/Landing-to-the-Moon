#pragma once

#include "control/AttitudeController.hpp"
#include "control/DescentPhase.hpp"
#include "control/GimbalController.hpp"
#include "control/ReferenceTrajectoryGuidance.hpp"
#include "control/RcsPulseModulator.hpp"
#include "control/RcsTorqueAllocator.hpp"
#include "math/Quaternion.hpp"
#include "math/Vector3.hpp"
#include "physics/rocket/ActuatorCommand.hpp"
#include "physics/Environment.hpp"
#include "physics/RigidBodyState.hpp"
#include "vehicle/LanderApi.hpp"

#include <string>

namespace lunar::control {

struct LandingAutopilotConfig {
    TrajectoryTrackerConfig trajectoryTracker;
    GimbalControllerConfig gimbal;
    AttitudeControllerConfig attitude;
    RcsPulseModulatorConfig pulse;
    RcsControlMode rcsMode = RcsControlMode::Continuous;
    std::string guidanceProfileName = "ReferenceTrajectory";
    double maxDesiredAttitudeSlewRateRadPerSec = 0.0;
};

class LandingAutopilot {
public:
    explicit LandingAutopilot(LandingAutopilotConfig config = {});

    void reset();

    physics::ActuatorCommand computeControl(
        const physics::RigidBodyState& state,
        const vehicle::LanderApi& lander,
        const physics::Environment& environment,
        double time) const;

    DescentPhase currentPhase(
        const physics::RigidBodyState& state,
        const physics::Environment& environment,
        double time = 0.0) const;

private:
    math::Quaternion slewLimitedDesiredAttitude(
        const math::Quaternion& targetAttitudeBodyToWorld,
        double time) const;

    LandingAutopilotConfig mConfig;
    ReferenceTrajectoryGuidance mGuidance;
    GimbalController mGimbalController;
    AttitudeController mAttitudeController;
    RcsTorqueAllocator mRcsAllocator;
    RcsPulseModulator mPulseModulator;
    mutable bool mHasDesiredAttitudeCommand = false;
    mutable double mLastDesiredAttitudeCommandTime = 0.0;
    mutable math::Quaternion mDesiredAttitudeCommandBodyToWorld = math::Quaternion::identity();
};

} // namespace lunar::control
