#pragma once

#include "control/GuidanceLaw.hpp"
#include "control/TrajectoryTracker.hpp"

namespace lunar::control {

class ReferenceTrajectoryGuidance final {
public:
    explicit ReferenceTrajectoryGuidance(TrajectoryTrackerConfig config = {});

    GuidanceCommand guidanceCommand(
        const physics::RigidBodyState& state,
        const physics::Environment& environment,
        double time) const;

    DescentPhase currentPhase(
        const physics::RigidBodyState& state,
        const physics::Environment& environment,
        double time) const;

private:
    TrajectoryTracker mTracker;
};

} // namespace lunar::control
