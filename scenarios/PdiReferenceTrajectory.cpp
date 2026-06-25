#include "scenarios/PdiReferenceTrajectory.hpp"

#include "math/MathUtils.hpp"
#include "math/QuinticPolynomial.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <stdexcept>

namespace lunar::scenarios {
namespace {

control::ReferenceTrajectoryPoint makeWorldPoint(
    const LandingSiteFrame& frame,
    const PdiReferenceKnot& knot)
{
    // Узел хранится в локальной PDI-системе, а трекер работает в мировой системе.
    // Здесь переводим позицию/скорость/ускорение и заодно строим плановое направление тяги.
    // Используется: scenarios PdiReferenceTrajectory.cpp makePdiReferenceTrajectory.
    control::ReferenceTrajectoryPoint point;
    point.time = knot.time;
    point.positionWorld = localToWorldPosition(frame, knot.localPosition);
    point.velocityWorld = localToWorldVector(frame, knot.localVelocity);
    point.accelerationWorld = localToWorldVector(frame, knot.localAcceleration);
    point.phase = knot.phase;
    point.maxTiltRad = knot.maxTiltRad;
    if (knot.hasPlannedAttitudeTiltRad) {
        const math::Vector3 horizontalVelocity{
            knot.localVelocity.x,
            0.0,
            knot.localVelocity.z
        };
        const math::Vector3 horizontalPosition{
            knot.localPosition.x,
            0.0,
            knot.localPosition.z
        };

        math::Vector3 retrogradeHorizontal = math::Vector3{-1.0, 0.0, 0.0};
        if (horizontalVelocity.norm() > 1.0e-9) {
            retrogradeHorizontal = (-horizontalVelocity).normalized();
        } else if (horizontalPosition.norm() > 1.0e-9) {
            retrogradeHorizontal = horizontalPosition.normalized();
        }

        // Плановая ориентация наклоняется против горизонтальной скорости:
        // на торможении аппарат заранее “смотрит” тягой туда, где нужно гасить скорость.
        // Используется: control TrajectoryTracker.cpp guidanceCommand.
        const math::Vector3 plannedLocalDirection = (
            std::cos(knot.plannedAttitudeTiltRad) * math::Vector3::unitY() +
            std::sin(knot.plannedAttitudeTiltRad) * retrogradeHorizontal
        ).normalized();

        point.hasPlannedThrustDirectionWorld = true;
        point.plannedThrustDirectionWorld =
            localToWorldVector(frame, plannedLocalDirection).normalized();
    }
    return point;
}

control::DescentPhase phaseForSegment(
    const PdiReferenceKnot& start,
    const PdiReferenceKnot& end,
    double alpha)
{
    return alpha < 0.88 ? start.phase : end.phase;
}

double tiltForSegment(
    const PdiReferenceKnot& start,
    const PdiReferenceKnot& end,
    double alpha)
{
    return (1.0 - alpha) * start.maxTiltRad + alpha * end.maxTiltRad;
}

double plannedAttitudeTiltForSegment(
    const PdiReferenceKnot& start,
    const PdiReferenceKnot& end,
    double alpha)
{
    const bool hasPlannedTilt = start.hasPlannedAttitudeTiltRad && end.hasPlannedAttitudeTiltRad;
    const double startTilt = hasPlannedTilt ? start.plannedAttitudeTiltRad : start.maxTiltRad;
    const double endTilt = hasPlannedTilt ? end.plannedAttitudeTiltRad : end.maxTiltRad;
    return (1.0 - alpha) * startTilt + alpha * endTilt;
}

} // namespace

control::ReferenceTrajectory makePdiReferenceTrajectory(
    const LandingSiteFrame& siteFrame,
    const PdiReferenceProfile& profile)
{
    // Между knot-ами строим quintic polynomial по x/y/z: он одновременно
    // сшивает позицию, скорость и ускорение без резких углов в reference.
    // Используется: scenarios AutoPdiTrajectoryPlanner.cpp planAutoPdiTrajectory.
    if (profile.knots == nullptr || profile.knots->GetLength() < 2) {
        throw std::runtime_error("PDI reference profile requires at least two knots.");
    }

    if (profile.sampleInterval <= 0.0) {
        throw std::runtime_error("PDI reference profile sample interval must be positive.");
    }

    std::unique_ptr<core::Sequence<PdiReferenceKnot>> knots(
        profile.knots->CloneSequence());
    core::SortSequence(
        knots.get(),
        [](const PdiReferenceKnot& left, const PdiReferenceKnot& right) {
            return left.time < right.time;
        });

    std::unique_ptr<core::Sequence<control::ReferenceTrajectoryPoint>> samples(
        core::MakeSequence<control::ReferenceTrajectoryPoint>());

    for (int segment = 0; segment + 1 < knots->GetLength(); ++segment) {
        const PdiReferenceKnot& start = knots->Get(segment);
        const PdiReferenceKnot& end = knots->Get(segment + 1);
        const double duration = end.time - start.time;

        if (duration <= 0.0) {
            throw std::runtime_error("PDI reference knot times must be increasing.");
        }

        const math::QuinticPolynomial x(
            start.localPosition.x,
            start.localVelocity.x,
            start.localAcceleration.x,
            end.localPosition.x,
            end.localVelocity.x,
            end.localAcceleration.x,
            duration);

        const math::QuinticPolynomial y(
            start.localPosition.y,
            start.localVelocity.y,
            start.localAcceleration.y,
            end.localPosition.y,
            end.localVelocity.y,
            end.localAcceleration.y,
            duration);

        const math::QuinticPolynomial z(
            start.localPosition.z,
            start.localVelocity.z,
            start.localAcceleration.z,
            end.localPosition.z,
            end.localVelocity.z,
            end.localAcceleration.z,
            duration);

        for (double t = 0.0; t < duration - 1.0e-9; t += profile.sampleInterval) {
            const double alpha = math::clamp(t / duration, 0.0, 1.0);

            PdiReferenceKnot sample;
            sample.time = start.time + t;
            sample.localPosition = {x.position(t), y.position(t), z.position(t)};
            sample.localVelocity = {x.velocity(t), y.velocity(t), z.velocity(t)};
            sample.localAcceleration = {x.acceleration(t), y.acceleration(t), z.acceleration(t)};
            sample.phase = phaseForSegment(start, end, alpha);
            sample.maxTiltRad = tiltForSegment(start, end, alpha);
            sample.hasPlannedAttitudeTiltRad =
                start.hasPlannedAttitudeTiltRad && end.hasPlannedAttitudeTiltRad;
            if (sample.hasPlannedAttitudeTiltRad) {
                sample.plannedAttitudeTiltRad =
                    plannedAttitudeTiltForSegment(start, end, alpha);
            }

            samples->Append(makeWorldPoint(siteFrame, sample));
        }
    }

    samples->Append(makeWorldPoint(siteFrame, knots->GetLast()));

    return control::ReferenceTrajectory{samples.release()};
}

} // namespace lunar::scenarios
