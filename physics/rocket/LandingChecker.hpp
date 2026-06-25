#pragma once

#include "math/MathUtils.hpp"
#include "math/Vector3.hpp"
#include "physics/Environment.hpp"
#include "physics/rocket/LanderGeometry.hpp"
#include "physics/rocket/LandingTypes.hpp"
#include "physics/RigidBodyState.hpp"

namespace lunar::physics {

// Классификатор результата посадки: из состояния аппарата получает метрики
// и переводит их в Flying/LandedSoft/Destroyed/etc.
// Используется: simulation RealtimeSimulation.cpp updateLandingReportFromState, simulation RealtimeSimulation.cpp finalizeContactLandingPose.
class LandingConditionChecker {
public:
    explicit LandingConditionChecker(
        const Environment& environment,
        LanderGeometry geometry,
        LandingCriteria criteria = {});

    // Считает скорости, высоты, расстояние до цели и наклон в терминах посадки.
    // Используется: simulation RealtimeSimulation.cpp updateLandingReportFromState, physics LandingChecker.cpp check.
    LandingMetrics computeMetrics(const RigidBodyState& state) const;
    LandingReport check(const RigidBodyState& state, double dryMass) const;
    LandingReport timeoutReport(const RigidBodyState& state, double dryMass) const;

private:
    LandingStatus classifyTouchdown(const LandingMetrics& metrics, bool hasFuelRemaining) const;

    const Environment& mEnvironment;
    LandingCriteria mCriteria;
    LanderGeometry mGeometry;
};

} // namespace lunar::physics
