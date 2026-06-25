#include "control/ReferenceTrajectory.hpp"

#include "math/MathUtils.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <utility>

namespace lunar::control {
namespace {

math::Vector3 lerp(const math::Vector3& a, const math::Vector3& b, double t) {
    return (1.0 - t) * a + t * b;
}

math::Vector3 normalizedLerpDirection(
    const math::Vector3& a,
    const math::Vector3& b,
    double t) {
    if (a.norm() <= 1.0e-12) {
        return b.normalized();
    }
    if (b.norm() <= 1.0e-12) {
        return a.normalized();
    }

    const math::Vector3 an = a.normalized();
    const math::Vector3 bn = b.normalized();
    const math::Vector3 blended = lerp(an, bn, t);
    if (blended.norm() > 1.0e-12) {
        return blended.normalized();
    }

    return t < 0.5 ? an : bn;
}

ReferenceTrajectoryPoint interpolate(
    const ReferenceTrajectoryPoint& a,
    const ReferenceTrajectoryPoint& b,
    double t) {
    ReferenceTrajectoryPoint result;
    result.time = (1.0 - t) * a.time + t * b.time;
    result.positionWorld = lerp(a.positionWorld, b.positionWorld, t);
    result.velocityWorld = lerp(a.velocityWorld, b.velocityWorld, t);
    result.accelerationWorld = lerp(a.accelerationWorld, b.accelerationWorld, t);
    result.phase = t < 0.5 ? a.phase : b.phase;
    result.maxTiltRad = (1.0 - t) * a.maxTiltRad + t * b.maxTiltRad;
    result.hasPlannedThrustDirectionWorld =
        a.hasPlannedThrustDirectionWorld && b.hasPlannedThrustDirectionWorld;
    if (result.hasPlannedThrustDirectionWorld) {
        result.plannedThrustDirectionWorld = normalizedLerpDirection(
            a.plannedThrustDirectionWorld,
            b.plannedThrustDirectionWorld,
            t);
    }
    return result;
}

} // namespace

ReferenceTrajectory::ReferenceTrajectory()
    : mPoints(core::MakeSequence<ReferenceTrajectoryPoint>()) {}

ReferenceTrajectory::ReferenceTrajectory(core::Sequence<ReferenceTrajectoryPoint>* points)
    : mPoints(nullptr) {
    std::unique_ptr<core::Sequence<ReferenceTrajectoryPoint>> ownedPoints(
        points != nullptr ? points : core::MakeSequence<ReferenceTrajectoryPoint>());
    if (ownedPoints->IsEmpty()) {
        mPoints = ownedPoints.release();
        return;
    }

    core::SortSequence(
        ownedPoints.get(),
        [](const ReferenceTrajectoryPoint& left, const ReferenceTrajectoryPoint& right) {
            return left.time < right.time;
        });

    for (int i = 1; i < ownedPoints->GetLength(); ++i) {
        if (ownedPoints->Get(i).time <= ownedPoints->Get(i - 1).time) {
            throw std::runtime_error("ReferenceTrajectory times must be strictly increasing.");
        }
    }
    mPoints = ownedPoints.release();
}

ReferenceTrajectory::~ReferenceTrajectory() {
    core::DeleteSequence(mPoints);
}

ReferenceTrajectory::ReferenceTrajectory(const ReferenceTrajectory& other)
    : mPoints(core::CloneSequenceOrEmpty(other.mPoints)) {}

ReferenceTrajectory& ReferenceTrajectory::operator=(const ReferenceTrajectory& other) {
    if (this != &other) {
        ReferenceTrajectory copy(other);
        swap(copy);
    }
    return *this;
}

ReferenceTrajectory::ReferenceTrajectory(ReferenceTrajectory&& other) noexcept
    : mPoints(other.mPoints) {
    other.mPoints = nullptr;
}

ReferenceTrajectory& ReferenceTrajectory::operator=(ReferenceTrajectory&& other) noexcept {
    if (this != &other) {
        core::DeleteSequence(mPoints);
        mPoints = other.mPoints;
        other.mPoints = nullptr;
    }
    return *this;
}

bool ReferenceTrajectory::empty() const {
    return mPoints == nullptr || mPoints->IsEmpty();
}

double ReferenceTrajectory::duration() const {
    return empty() ? 0.0 : mPoints->GetLast().time;
}

const core::Sequence<ReferenceTrajectoryPoint>* ReferenceTrajectory::points() const {
    return mPoints;
}

ReferenceTrajectoryPoint ReferenceTrajectory::sampleByTime(double time) const {
    if (empty()) {
        throw std::runtime_error("Cannot sample an empty ReferenceTrajectory.");
    }
    if (mPoints->GetLength() == 1 || time <= mPoints->GetFirst().time) {
        return mPoints->GetFirst();
    }
    if (time >= mPoints->GetLast().time) {
        return mPoints->GetLast();
    }

    int upperIndex = 1;
    while (upperIndex < mPoints->GetLength() &&
           mPoints->Get(upperIndex).time <= time) {
        ++upperIndex;
    }
    const ReferenceTrajectoryPoint& b = mPoints->Get(upperIndex);
    const ReferenceTrajectoryPoint& a = mPoints->Get(upperIndex - 1);
    const double span = b.time - a.time;
    const double t = span > 0.0 ? (time - a.time) / span : 0.0;
    return interpolate(a, b, math::clamp(t, 0.0, 1.0));
}

ReferenceTrajectoryPoint ReferenceTrajectory::sampleByProgress(
    const math::Vector3& currentPositionWorld,
    double lookaheadTime) const {
    const double closestTime = closestTimeTo(currentPositionWorld);
    return sampleByTime(closestTime + std::max(0.0, lookaheadTime));
}

double ReferenceTrajectory::closestTimeTo(const math::Vector3& currentPositionWorld) const {
    if (empty()) {
        throw std::runtime_error("Cannot search an empty ReferenceTrajectory.");
    }

    int bestIndex = 0;
    double bestDistanceSquared =
        (mPoints->GetFirst().positionWorld - currentPositionWorld).normSquared();

    for (int i = 1; i < mPoints->GetLength(); ++i) {
        const double distanceSquared =
            (mPoints->Get(i).positionWorld - currentPositionWorld).normSquared();
        if (distanceSquared < bestDistanceSquared) {
            bestDistanceSquared = distanceSquared;
            bestIndex = i;
        }
    }

    return mPoints->Get(bestIndex).time;
}

void ReferenceTrajectory::swap(ReferenceTrajectory& other) noexcept {
    core::SwapSequencePointers(mPoints, other.mPoints);
}

} // namespace lunar::control
