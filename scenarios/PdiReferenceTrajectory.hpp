#pragma once

#include "control/ReferenceTrajectory.hpp"
#include "core/sequence/SequenceHelpers.hpp"
#include "math/Vector3.hpp"
#include "scenarios/LandingSiteFrame.hpp"

#include <utility>

namespace lunar::scenarios {

// Один knot PDI-профиля в локальной системе посадки: позиция/скорость/ускорение,
// фаза и ограничения по наклону.
// Используется: scenarios AutoPdiTrajectoryPlanner.cpp makeKnot, scenarios PdiReferenceTrajectory.cpp makePdiReferenceTrajectory.
struct PdiReferenceKnot {
    double time = 0.0;
    math::Vector3 localPosition;
    math::Vector3 localVelocity;
    math::Vector3 localAcceleration;
    control::DescentPhase phase = control::DescentPhase::Braking;
    double maxTiltRad = 0.0;
    bool hasPlannedAttitudeTiltRad = false;
    double plannedAttitudeTiltRad = 0.0;
};

// Набор knot-ов и шаг дискретизации, из которого строится reference trajectory.
// Используется: scenarios AutoPdiTrajectoryPlanner.cpp planAutoPdiTrajectory, scenarios PdiReferenceTrajectory.cpp makePdiReferenceTrajectory.
struct PdiReferenceProfile {
    core::Sequence<PdiReferenceKnot>* knots = core::MakeSequence<PdiReferenceKnot>();
    double sampleInterval = 0.25;

    PdiReferenceProfile() = default;

    ~PdiReferenceProfile() {
        core::DeleteSequence(knots);
    }

    PdiReferenceProfile(const PdiReferenceProfile& other)
        : knots(core::CloneSequenceOrEmpty(other.knots)),
          sampleInterval(other.sampleInterval) {}

    PdiReferenceProfile& operator=(const PdiReferenceProfile& other) {
        if (this != &other) {
            PdiReferenceProfile copy(other);
            swap(copy);
        }
        return *this;
    }

    PdiReferenceProfile(PdiReferenceProfile&& other) noexcept
        : knots(other.knots),
          sampleInterval(other.sampleInterval) {
        other.knots = nullptr;
    }

    PdiReferenceProfile& operator=(PdiReferenceProfile&& other) noexcept {
        if (this != &other) {
            core::DeleteSequence(knots);
            knots = other.knots;
            sampleInterval = other.sampleInterval;
            other.knots = nullptr;
        }
        return *this;
    }

    void swap(PdiReferenceProfile& other) noexcept {
        core::SwapSequencePointers(knots, other.knots);
        using std::swap;
        swap(sampleInterval, other.sampleInterval);
    }
};

// Переводит локальные PDI knot-ы в world-space reference trajectory.
// Используется: scenarios AutoPdiTrajectoryPlanner.cpp planAutoPdiTrajectory.
control::ReferenceTrajectory makePdiReferenceTrajectory(
    const LandingSiteFrame& siteFrame,
    const PdiReferenceProfile& profile);

} // namespace lunar::scenarios
