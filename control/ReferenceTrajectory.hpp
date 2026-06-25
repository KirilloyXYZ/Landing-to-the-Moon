#pragma once

#include "control/DescentPhase.hpp"
#include "core/sequence/SequenceHelpers.hpp"
#include "math/Vector3.hpp"

namespace lunar::control {

struct ReferenceTrajectoryPoint {
    double time = 0.0;
    math::Vector3 positionWorld;
    math::Vector3 velocityWorld;
    math::Vector3 accelerationWorld;
    DescentPhase phase = DescentPhase::Braking;
    double maxTiltRad = 0.0;
    bool hasPlannedThrustDirectionWorld = false;
    math::Vector3 plannedThrustDirectionWorld = math::Vector3::zero();
};

class ReferenceTrajectory {
public:
    ReferenceTrajectory();
    explicit ReferenceTrajectory(core::Sequence<ReferenceTrajectoryPoint>* points);
    ~ReferenceTrajectory();

    ReferenceTrajectory(const ReferenceTrajectory& other);
    ReferenceTrajectory& operator=(const ReferenceTrajectory& other);
    ReferenceTrajectory(ReferenceTrajectory&& other) noexcept;
    ReferenceTrajectory& operator=(ReferenceTrajectory&& other) noexcept;

    bool empty() const;
    double duration() const;
    const core::Sequence<ReferenceTrajectoryPoint>* points() const;

    ReferenceTrajectoryPoint sampleByTime(double time) const;
    ReferenceTrajectoryPoint sampleByProgress(
        const math::Vector3& currentPositionWorld,
        double lookaheadTime) const;

    double closestTimeTo(const math::Vector3& currentPositionWorld) const;

private:
    void swap(ReferenceTrajectory& other) noexcept;

    core::Sequence<ReferenceTrajectoryPoint>* mPoints = nullptr;
};

} // namespace lunar::control
