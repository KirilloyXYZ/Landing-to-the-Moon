#pragma once

#include "core/sequence/SequenceHelpers.hpp"
#include "math/Vector3.hpp"
#include "physics/Environment.hpp"
#include "physics/RigidBodyState.hpp"

#include <cstddef>

namespace lunar::physics {

// Отчет по одной опорной точке шасси: где она в Body/World и насколько высоко над рельефом.
// Используется: physics LanderGeometry.cpp lowestContactPoint, physics LandingChecker.cpp computeMetrics.
struct ContactPointReport {
    std::size_t index = 0;
    math::Vector3 pointBody;
    math::Vector3 pointWorld;
    double height = 0.0;
};

// Физическая геометрия посадки: только точки контакта ног, без визуальных мешей.
// Используется: physics LandingChecker.cpp computeMetrics, physics LandingLegContact.cpp compute, simulation VisualTelemetry.cpp makeVisualTelemetry.
class LanderGeometry {
public:
    explicit LanderGeometry(core::Sequence<math::Vector3>* landingContactPointsBody);
    ~LanderGeometry();
    LanderGeometry(const LanderGeometry& other);
    LanderGeometry& operator=(const LanderGeometry& other);
    LanderGeometry(LanderGeometry&& other) noexcept;
    LanderGeometry& operator=(LanderGeometry&& other) noexcept;

    void swap(LanderGeometry& other) noexcept;
    const core::Sequence<math::Vector3>* landingContactPointsBody() const;
    core::Sequence<math::Vector3>* landingContactPointsWorld(
        const RigidBodyState& state) const;
    ContactPointReport lowestContactPoint(const RigidBodyState& state, const Environment& environment) const;
    double nominalUprightClearance() const;
    double contactBoundingRadius() const;

private:
    LanderGeometry();
    friend class Lander;
    friend class LandingConditionChecker;

    core::Sequence<math::Vector3>* mLandingContactPointsBody = nullptr;
};

} // namespace lunar::physics
