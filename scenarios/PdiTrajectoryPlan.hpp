#pragma once

#include "control/ReferenceTrajectory.hpp"
#include "scenarios/PdiReferenceTrajectory.hpp"

namespace lunar::scenarios {

// Пара “человеческий профиль knot-ов + готовая reference trajectory”.
// Используется: scenarios AutoPdiTrajectoryPlanner.cpp planAutoPdiTrajectory, scenarios NearOrbitalDescent.cpp configureNearOrbitalTrajectoryTracker.
struct PdiTrajectoryPlan {
    PdiReferenceProfile profile;
    control::ReferenceTrajectory referenceTrajectory;
};

} // namespace lunar::scenarios
