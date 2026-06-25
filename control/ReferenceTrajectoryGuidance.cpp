#include "control/ReferenceTrajectoryGuidance.hpp"

namespace lunar::control {

ReferenceTrajectoryGuidance::ReferenceTrajectoryGuidance(TrajectoryTrackerConfig config)
    : mTracker(config) {}

GuidanceCommand ReferenceTrajectoryGuidance::guidanceCommand(
    const physics::RigidBodyState& state,
    const physics::Environment& environment,
    double time) const {
    return mTracker.guidanceCommand(state, environment, time);
}

DescentPhase ReferenceTrajectoryGuidance::currentPhase(
    const physics::RigidBodyState& state,
    const physics::Environment& environment,
    double time) const {
    return mTracker.currentPhase(state, environment, time);
}

} // namespace lunar::control
