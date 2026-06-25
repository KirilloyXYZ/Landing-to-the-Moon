#pragma once

#include "control/DescentPhase.hpp"
#include "control/ReferenceTrajectory.hpp"
#include "math/Quaternion.hpp"
#include "math/Vector3.hpp"
#include "physics/Environment.hpp"
#include "physics/RigidBodyState.hpp"

namespace lunar::control {

struct GuidanceCommand {
    math::Vector3 desiredAccelerationWorld = math::Vector3::zero();
    math::Vector3 desiredForceWorld = math::Vector3::zero();
    math::Vector3 desiredThrustAxisWorld = math::Vector3::unitY();
    math::Quaternion desiredAttitudeBodyToWorld = math::Quaternion::identity();
    math::Vector3 desiredAngularRateBody = math::Vector3::zero();

    DescentPhase phase = DescentPhase::Braking;
    ReferenceTrajectoryPoint reference;
    math::Vector3 positionErrorWorld = math::Vector3::zero();
    math::Vector3 velocityErrorWorld = math::Vector3::zero();
    double positionErrorNorm = 0.0;
    double velocityErrorNorm = 0.0;
};

} // namespace lunar::control
