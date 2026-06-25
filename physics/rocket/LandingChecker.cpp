#include "physics/rocket/LandingChecker.hpp"

#include <cmath>

namespace lunar::physics {
namespace {

const double kExactContactBandM = 12.0;

} // namespace

LandingConditionChecker::LandingConditionChecker(
    const Environment& environment,
    LanderGeometry geometry,
    LandingCriteria criteria)
    : mEnvironment(environment),
      mCriteria(criteria),
      mGeometry() {
    mGeometry.swap(geometry);
}

LandingMetrics LandingConditionChecker::computeMetrics(const RigidBodyState& state) const {
    LandingMetrics metrics;

    const LocalSurfaceFrame attitudeFrame =
        mEnvironment.localSurfaceFrame(state.positionWorld, state.velocityWorld);

    const double centerClearanceM = mEnvironment.terrainClearance(state.positionWorld);
    const double contactRadiusM = mGeometry.contactBoundingRadius();
    if (centerClearanceM > contactRadiusM + kExactContactBandM) {
        // Далеко над поверхностью точная “самая нижняя лапа + terrain normal”
        // ничего не меняет в статусе: touchdown невозможен, а дорогие кратеры уже заметны.
        // Используется: physics LandingChecker.cpp check.
        metrics.centerOfMassHeight = centerClearanceM;
        metrics.gearHeight = centerClearanceM - contactRadiusM;
        metrics.height = metrics.gearHeight;

        metrics.verticalSpeed = math::dot(state.velocityWorld, attitudeFrame.up);
        const math::Vector3 horizontalVelocity =
            state.velocityWorld - metrics.verticalSpeed * attitudeFrame.up;
        metrics.horizontalSpeed = horizontalVelocity.norm();
        metrics.totalSpeed = state.velocityWorld.norm();

        const math::Vector3 targetDelta = state.positionWorld - mEnvironment.targetWorld();
        const math::Vector3 horizontalTargetDelta =
            targetDelta - math::dot(targetDelta, attitudeFrame.up) * attitudeFrame.up;
        metrics.distanceToTarget = horizontalTargetDelta.norm();

        const math::Vector3 bodyUpWorld =
            state.orientationBodyToWorld.rotateBodyToWorld(math::Vector3::unitY());
        const double dotUp = math::clampUnit(math::dot(bodyUpWorld, attitudeFrame.up));
        metrics.tiltAngle = std::acos(dotUp);
        metrics.angularSpeed = state.angularVelocityBody.norm();
        return metrics;
    }

    const ContactPointReport lowestContact = mGeometry.lowestContactPoint(state, mEnvironment);
    metrics.centerOfMassHeight = centerClearanceM;
    metrics.gearHeight = lowestContact.height;
    metrics.height = metrics.gearHeight;

    // Кинематические величины для критериев посадки считаются в точке
    // первого контакта, а не только в центре масс.
    const math::Vector3 contactArmWorld = lowestContact.pointWorld - state.positionWorld;
    const math::Vector3 angularVelocityWorld =
        state.orientationBodyToWorld.rotateBodyToWorld(state.angularVelocityBody);
    const math::Vector3 contactVelocityWorld =
        state.velocityWorld + math::cross(angularVelocityWorld, contactArmWorld);
    const LocalSurfaceFrame contactFrame =
        mEnvironment.terrainSurfaceFrame(lowestContact.pointWorld, contactVelocityWorld);
    metrics.verticalSpeed = contactFrame.verticalSpeed;
    metrics.horizontalSpeed = contactFrame.horizontalSpeed;
    metrics.totalSpeed = contactVelocityWorld.norm();

    const math::Vector3 targetDelta = state.positionWorld - mEnvironment.targetWorld();
    const math::Vector3 horizontalTargetDelta =
        targetDelta - math::dot(targetDelta, attitudeFrame.up) * attitudeFrame.up;
    metrics.distanceToTarget = horizontalTargetDelta.norm();

    // Угол наклона: сравниваем ось +Y аппарата с локальной вертикалью.
    const math::Vector3 bodyUpWorld =
        state.orientationBodyToWorld.rotateBodyToWorld(math::Vector3::unitY());
    const double dotUp = math::clampUnit(math::dot(bodyUpWorld, attitudeFrame.up));
    metrics.tiltAngle = std::acos(dotUp);

    metrics.angularSpeed = state.angularVelocityBody.norm();
    return metrics;
}

LandingReport LandingConditionChecker::check(const RigidBodyState& state, double dryMass) const {
    LandingReport report;
    report.metrics = computeMetrics(state);
    report.hasFuelRemaining = state.mass > dryMass;
    report.touchdown = report.metrics.height <= 0.0;

    if (report.metrics.height > 0.0 && !report.hasFuelRemaining) {
        report.status = LandingStatus::OutOfFuel;
        return report;
    }

    if (report.metrics.height > 0.0) {
        report.status = LandingStatus::Flying;
        return report;
    }

    report.status = classifyTouchdown(report.metrics, report.hasFuelRemaining);
    return report;
}

LandingReport LandingConditionChecker::timeoutReport(const RigidBodyState& state, double dryMass) const {
    LandingReport report;
    report.status = LandingStatus::Timeout;
    report.metrics = computeMetrics(state);
    report.hasFuelRemaining = state.mass > dryMass;
    report.touchdown = report.metrics.height <= 0.0;
    return report;
}

LandingStatus LandingConditionChecker::classifyTouchdown(
    const LandingMetrics& metrics,
    bool hasFuelRemaining) const {

    const double absVerticalSpeed = std::abs(metrics.verticalSpeed);

    // Мягкая посадка - это единственный полностью успешный режим.
    const bool soft =
        absVerticalSpeed < mCriteria.maxSoftAbsVerticalSpeed &&
        metrics.horizontalSpeed < mCriteria.maxSoftHorizontalSpeed &&
        metrics.distanceToTarget < mCriteria.maxSoftDistanceToTarget &&
        metrics.tiltAngle < mCriteria.maxSoftTiltAngle &&
        metrics.angularSpeed < mCriteria.maxSoftAngularSpeed &&
        hasFuelRemaining;

    if (soft) {
        return LandingStatus::LandedSoft;
    }

    const bool destroyed =
        absVerticalSpeed > mCriteria.maxSurvivableAbsVerticalSpeed ||
        metrics.horizontalSpeed > mCriteria.maxSurvivableHorizontalSpeed ||
        metrics.tiltAngle > mCriteria.maxSurvivableTiltAngle ||
        metrics.angularSpeed > mCriteria.maxSurvivableAngularSpeed;

    if (destroyed) {
        return LandingStatus::Destroyed;
    }

    if (metrics.tiltAngle > mCriteria.tipOverTiltAngle) {
        return LandingStatus::TippedOver;
    }

    const bool hardButSurvivable =
        absVerticalSpeed <= mCriteria.maxHardAbsVerticalSpeed &&
        metrics.horizontalSpeed <= mCriteria.maxHardHorizontalSpeed &&
        metrics.tiltAngle <= mCriteria.maxHardTiltAngle &&
        metrics.angularSpeed <= mCriteria.maxHardAngularSpeed;

    return hardButSurvivable ? LandingStatus::LandedHard : LandingStatus::Destroyed;
}

} // namespace lunar::physics
