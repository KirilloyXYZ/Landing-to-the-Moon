#include "control/TrajectoryTracker.hpp"

#include "math/Matrix3.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace lunar::control {
namespace {

TrajectoryTrackerConfig takeConfig(TrajectoryTrackerConfig& source) {
    TrajectoryTrackerConfig result;
    std::swap(result, source);
    return result;
}

bool isTerminalPhase(DescentPhase phase) {
    return phase == DescentPhase::TerminalDescent || phase == DescentPhase::Touchdown;
}

double smoothStep01(double value) {
    const double t = math::clamp(value, 0.0, 1.0);
    return t * t * (3.0 - 2.0 * t);
}

double smoothBelowThresholdBlend(
    double value,
    double threshold,
    double blendBand) {
    if (blendBand <= 0.0) {
        return value <= threshold ? 1.0 : 0.0;
    }

    return smoothStep01((threshold + blendBand - value) / blendBand);
}

math::Vector3 normalizedOrFallback(
    const math::Vector3& vector,
    const math::Vector3& fallback) {
    const double length = vector.norm();
    if (length <= 1.0e-12) {
        return fallback.normalized();
    }

    return vector / length;
}

math::Vector3 rotateDirectionToward(
    const math::Vector3& from,
    const math::Vector3& to,
    double maxAngleRad) {
    const math::Vector3 fromUnit = from.normalized();
    const math::Vector3 toUnit = to.normalized();
    const double angle = std::acos(math::clampUnit(math::dot(fromUnit, toUnit)));
    if (angle <= maxAngleRad || angle <= 1.0e-9) {
        return toUnit;
    }

    const math::Vector3 tangent =
        toUnit - math::dot(toUnit, fromUnit) * fromUnit;
    if (tangent.norm() <= 1.0e-12) {
        return fromUnit;
    }

    return (
        std::cos(maxAngleRad) * fromUnit +
        std::sin(maxAngleRad) * tangent.normalized()
    ).normalized();
}

math::Vector3 projectOntoPlane(
    const math::Vector3& vector,
    const math::Vector3& normal) {
    return vector - math::dot(vector, normal) * normal;
}

math::Quaternion orientationFromBodyYAndForwardHint(
    const math::Vector3& bodyYWorld,
    const math::Vector3& forwardHintWorld,
    const math::Vector3& fallbackForwardWorld) {
    const math::Vector3 bodyY = bodyYWorld.normalized();
    math::Vector3 bodyZCandidate = projectOntoPlane(forwardHintWorld, bodyY);

    if (!bodyZCandidate.isFinite() || bodyZCandidate.norm() <= 1.0e-12) {
        bodyZCandidate = projectOntoPlane(fallbackForwardWorld, bodyY);
    }

    if (!bodyZCandidate.isFinite() || bodyZCandidate.norm() <= 1.0e-12) {
        math::Vector3 reference = math::Vector3::unitZ();
        if (std::abs(math::dot(reference, bodyY)) > 0.95) {
            reference = math::Vector3::unitX();
        }
        bodyZCandidate = projectOntoPlane(reference, bodyY);
    }

    math::Vector3 bodyZ = bodyZCandidate.normalized();
    const math::Vector3 bodyX = math::cross(bodyY, bodyZ).normalized();
    bodyZ = math::cross(bodyX, bodyY).normalized();

    return math::Quaternion::fromRotationMatrix(math::Matrix3{
        bodyX.x, bodyY.x, bodyZ.x,
        bodyX.y, bodyY.y, bodyZ.y,
        bodyX.z, bodyY.z, bodyZ.z
    });
}

math::Vector3 stableHorizontalFallback(const math::Vector3& localUp) {
    math::Vector3 reference = math::Vector3::unitX();
    if (std::abs(math::dot(reference, localUp)) > 0.90) {
        reference = math::Vector3::unitZ();
    }

    return normalizedOrFallback(projectOntoPlane(reference, localUp), reference);
}

double directionTiltRad(
    const math::Vector3& direction,
    const math::Vector3& localUp) {
    return std::acos(math::clampUnit(math::dot(direction.normalized(), localUp)));
}

math::Vector3 directionWithTilt(
    const math::Vector3& horizontalHint,
    double tiltRad,
    const math::Vector3& localUp) {
    const math::Vector3 horizontalDirection = normalizedOrFallback(
        projectOntoPlane(horizontalHint, localUp),
        stableHorizontalFallback(localUp));

    return (
        std::cos(tiltRad) * localUp +
        std::sin(tiltRad) * horizontalDirection
    ).normalized();
}

math::Vector3 constrainDirectionToTiltBand(
    const math::Vector3& direction,
    double minTiltRad,
    double maxTiltRad,
    const math::Vector3& localUp,
    const math::Vector3& horizontalHint) {

    const double minTilt = std::max(0.0, minTiltRad);
    const double maxTilt = std::max(minTilt, maxTiltRad);
    const math::Vector3 unitDirection = normalizedOrFallback(direction, localUp);
    const double tilt = directionTiltRad(unitDirection, localUp);

    if (tilt >= minTilt && tilt <= maxTilt) {
        return unitDirection;
    }

    if (tilt < minTilt) {
        return directionWithTilt(horizontalHint, minTilt, localUp);
    }

    const math::Vector3 horizontal = projectOntoPlane(unitDirection, localUp);
    return directionWithTilt(
        horizontal.norm() > 1.0e-12 ? horizontal : horizontalHint,
        maxTilt,
        localUp);
}

} // namespace

TrajectoryTracker::TrajectoryTracker(TrajectoryTrackerConfig config)
    : mConfig(takeConfig(config)) {}

bool TrajectoryTracker::hasReferenceTrajectory() const {
    return !mConfig.referenceTrajectory.empty();
}

const ReferenceTrajectory& TrajectoryTracker::referenceTrajectory() const {
    return mConfig.referenceTrajectory;
}

ReferenceTrajectoryPoint TrajectoryTracker::currentReference(
    const physics::RigidBodyState& state,
    const physics::Environment& environment,
    double elapsedTime) const {
    if (mConfig.referenceTrajectory.empty()) {
        throw std::runtime_error("TrajectoryTracker requires a non-empty reference trajectory.");
    }

    const ReferenceTrajectoryPoint proposed = progressReference(state, environment, elapsedTime);

    if (isTerminalPhase(proposed.phase) && !terminalSegmentArmed(state, environment)) {
        if (mConfig.useElapsedTimeProgress && std::isfinite(elapsedTime)) {
            ReferenceTrajectoryPoint guardedReference =
                nonTerminalReferenceByTime(elapsedTime + std::max(0.0, mConfig.lookaheadTime));
            if (guardedReference.time >= mConfig.referenceTrajectory.duration() - 1.0e-6) {
                guardedReference.hasPlannedThrustDirectionWorld = false;
                guardedReference.plannedThrustDirectionWorld = math::Vector3::zero();
            }
            return guardedReference;
        }
        return nonTerminalReference(state.positionWorld, mConfig.lookaheadTime);
    }

    return proposed;
}

DescentPhase TrajectoryTracker::currentPhase(
    const physics::RigidBodyState& state,
    const physics::Environment& environment,
    double elapsedTime) const {
    return currentReference(state, environment, elapsedTime).phase;
}

GuidanceCommand TrajectoryTracker::guidanceCommand(
    const physics::RigidBodyState& state,
    const physics::Environment& environment,
    double elapsedTime) const {
    if (!state.isFinite() || state.mass <= 0.0) {
        throw std::runtime_error("TrajectoryTracker received an invalid rigid-body state.");
    }

    const ReferenceTrajectoryPoint reference = currentReference(state, environment, elapsedTime);
    const math::Vector3 desiredAcceleration =
        desiredAccelerationForReference(state, environment, reference);
    const math::Vector3 rawDesiredForce =
        state.mass * (desiredAcceleration - environment.gravityAt(state.positionWorld));
    const math::Vector3 desiredThrustAxis =
        desiredThrustAxisForReference(state, environment, reference, rawDesiredForce);
    const double desiredMainForceMagnitude =
        std::max(0.0, math::dot(rawDesiredForce, desiredThrustAxis));

    GuidanceCommand command;
    command.desiredAccelerationWorld = desiredAcceleration;
    command.desiredForceWorld = desiredMainForceMagnitude * desiredThrustAxis;
    command.desiredThrustAxisWorld = desiredThrustAxis;
    command.desiredAttitudeBodyToWorld =
        desiredAttitudeForCommand(state, environment, reference, desiredThrustAxis);
    command.desiredAngularRateBody = math::Vector3::zero();
    command.phase = reference.phase;
    command.reference = reference;
    command.positionErrorWorld = reference.positionWorld - state.positionWorld;
    command.velocityErrorWorld = reference.velocityWorld - state.velocityWorld;
    command.positionErrorNorm = command.positionErrorWorld.norm();
    command.velocityErrorNorm = command.velocityErrorWorld.norm();
    return command;
}

math::Vector3 TrajectoryTracker::desiredAccelerationForReference(
    const physics::RigidBodyState& state,
    const physics::Environment& environment,
    const ReferenceTrajectoryPoint& reference) const {
    const auto frame = environment.localSurfaceFrame(state.positionWorld, state.velocityWorld);
    const auto referenceFrame =
        environment.localSurfaceFrame(reference.positionWorld, reference.velocityWorld);

    const bool terminal = isTerminalPhase(reference.phase);
    double verticalCaptureBlend = 0.0;
    if (!terminal && reference.phase == DescentPhase::Approach) {
        const double altitudeBlend = smoothBelowThresholdBlend(
            referenceFrame.height,
            mConfig.verticalCaptureReferenceAltitudeM,
            mConfig.verticalCaptureReferenceAltitudeBlendBandM);
        const double horizontalSpeedBlend = smoothBelowThresholdBlend(
            referenceFrame.horizontalSpeed,
            mConfig.verticalCaptureReferenceHorizontalSpeedMps,
            mConfig.verticalCaptureReferenceHorizontalSpeedBlendBandMps);
        verticalCaptureBlend = altitudeBlend * horizontalSpeedBlend;
    }

    const double approachPositionGain =
        (1.0 - verticalCaptureBlend) * mConfig.positionGain +
        verticalCaptureBlend * mConfig.verticalCapturePositionGain;
    const double approachVelocityGain =
        (1.0 - verticalCaptureBlend) * mConfig.velocityGain +
        verticalCaptureBlend * mConfig.verticalCaptureVelocityGain;

    const double positionGain =
        terminal ? mConfig.terminalPositionGain : approachPositionGain;
    const double velocityGain =
        terminal ? mConfig.terminalVelocityGain : approachVelocityGain;

    const math::Vector3 positionError = reference.positionWorld - state.positionWorld;
    const math::Vector3 velocityError = reference.velocityWorld - state.velocityWorld;

    math::Vector3 acceleration = reference.accelerationWorld +
                                 positionGain * positionError +
                                 velocityGain * velocityError;

    acceleration = clampHorizontalAcceleration(
        acceleration,
        mConfig.maxHorizontalAcceleration,
        frame.up);

    const double verticalAcceleration = math::dot(acceleration, frame.up);
    double clampedVerticalAcceleration = math::clamp(
        verticalAcceleration,
        -mConfig.maxVerticalAcceleration,
        mConfig.maxVerticalAcceleration);

    if (mConfig.preventDownwardThrustCommand) {
        const double gravityVerticalAcceleration =
            math::dot(environment.gravityAt(state.positionWorld), frame.up);
        const double minUpwardSpecificForce =
            std::max(0.0, mConfig.minUpwardSpecificForce);
        clampedVerticalAcceleration = std::max(
            clampedVerticalAcceleration,
            gravityVerticalAcceleration + minUpwardSpecificForce);
    }

    acceleration = (acceleration - verticalAcceleration * frame.up) +
                   clampedVerticalAcceleration * frame.up;

    return acceleration;
}

math::Vector3 TrajectoryTracker::desiredThrustAxisForReference(
    const physics::RigidBodyState& state,
    const physics::Environment& environment,
    const ReferenceTrajectoryPoint& reference,
    const math::Vector3& rawDesiredForceWorld) const {
    const auto frame = environment.localSurfaceFrame(state.positionWorld, state.velocityWorld);
    const double maxTilt = reference.maxTiltRad > 0.0 ? reference.maxTiltRad : mConfig.defaultMaxTiltRad;
    const math::Vector3 forceDirection =
        clampDirectionToTilt(rawDesiredForceWorld, maxTilt, frame.up);

    if (mConfig.usePlannedAttitudeProfile) {
        return plannedAttitudeDirectionWorld(reference, forceDirection, maxTilt, frame.up);
    }

    return forceDirection;
}

math::Quaternion TrajectoryTracker::desiredAttitudeForCommand(
    const physics::RigidBodyState& state,
    const physics::Environment& environment,
    const ReferenceTrajectoryPoint& reference,
    const math::Vector3& desiredThrustAxisWorld) const {
    const auto frame = environment.localSurfaceFrame(state.positionWorld, state.velocityWorld);

    const math::Vector3 horizontalVelocity =
        projectOntoPlane(state.velocityWorld, frame.up);
    const math::Vector3 referenceHorizontalVelocity =
        projectOntoPlane(reference.velocityWorld, frame.up);
    const math::Vector3 targetLine =
        projectOntoPlane(environment.targetWorld() - state.positionWorld, frame.up);
    const math::Vector3 referenceCorridor =
        projectOntoPlane(reference.positionWorld - environment.targetWorld(), frame.up);
    const math::Vector3 fallbackForward = stableHorizontalFallback(frame.up);

    math::Vector3 forwardHint = fallbackForward;
    if (horizontalVelocity.norm() >= mConfig.attitudeForwardMinHorizontalSpeedMps) {
        forwardHint = horizontalVelocity;
    } else if (referenceHorizontalVelocity.norm() >=
               mConfig.attitudeReferenceForwardMinHorizontalSpeedMps) {
        forwardHint = referenceHorizontalVelocity;
    } else if (targetLine.norm() > 1.0e-6) {
        forwardHint = targetLine;
    } else if (referenceCorridor.norm() > 1.0e-6) {
        forwardHint = -referenceCorridor;
    }

    return orientationFromBodyYAndForwardHint(
        desiredThrustAxisWorld,
        forwardHint,
        fallbackForward);
}

ReferenceTrajectoryPoint TrajectoryTracker::progressReference(
    const physics::RigidBodyState& state,
    const physics::Environment&,
    double elapsedTime) const {
    if (mConfig.useElapsedTimeProgress && std::isfinite(elapsedTime)) {
        const double referenceTime = std::max(0.0, elapsedTime) + std::max(0.0, mConfig.lookaheadTime);
        return mConfig.referenceTrajectory.sampleByTime(referenceTime);
    }

    return mConfig.referenceTrajectory.sampleByProgress(
        state.positionWorld,
        mConfig.lookaheadTime);
}

bool TrajectoryTracker::terminalSegmentArmed(
    const physics::RigidBodyState& state,
    const physics::Environment& environment) const {
    const auto frame = environment.localSurfaceFrame(state.positionWorld, state.velocityWorld);

    const math::Vector3 toTarget = environment.targetWorld() - state.positionWorld;
    const double verticalComponent = math::dot(toTarget, frame.up);
    const math::Vector3 horizontalToTarget = toTarget - verticalComponent * frame.up;
    const double targetRange = horizontalToTarget.norm();

    return frame.height <= mConfig.terminalArmAltitudeM &&
           frame.horizontalSpeed <= mConfig.terminalArmHorizontalSpeedMps &&
           targetRange <= mConfig.terminalArmRangeM;
}

ReferenceTrajectoryPoint TrajectoryTracker::nonTerminalReferenceByTime(double referenceTime) const {
    const auto* points = mConfig.referenceTrajectory.points();
    if (points == nullptr || points->IsEmpty()) {
        throw std::runtime_error("Cannot sample an empty ReferenceTrajectory.");
    }

    DescentPhase fallbackPhase = points->GetFirst().phase;
    double nonTerminalMaxTiltRad = points->GetFirst().maxTiltRad;
    for (int i = 0; i < points->GetLength(); ++i) {
        const auto& point = points->Get(i);
        if (point.time > referenceTime) {
            break;
        }
        if (!isTerminalPhase(point.phase)) {
            fallbackPhase = point.phase;
            nonTerminalMaxTiltRad = point.maxTiltRad;
        }
    }

    ReferenceTrajectoryPoint result = mConfig.referenceTrajectory.sampleByTime(referenceTime);
    result.phase = fallbackPhase;
    result.maxTiltRad = nonTerminalMaxTiltRad;
    if (result.hasPlannedThrustDirectionWorld) {
        bool foundFallbackPlannedDirection = false;
        math::Vector3 fallbackPlannedDirection = result.plannedThrustDirectionWorld;
        for (int i = 0; i < points->GetLength(); ++i) {
            const auto& point = points->Get(i);
            if (point.time > referenceTime) {
                break;
            }
            if (!isTerminalPhase(point.phase) && point.hasPlannedThrustDirectionWorld) {
                fallbackPlannedDirection = point.plannedThrustDirectionWorld;
                foundFallbackPlannedDirection = true;
            }
        }
        if (foundFallbackPlannedDirection) {
            result.plannedThrustDirectionWorld = fallbackPlannedDirection;
        }
    }
    return result;
}

ReferenceTrajectoryPoint TrajectoryTracker::nonTerminalReference(
    const math::Vector3& currentPositionWorld,
    double lookaheadTime) const {
    const auto* points = mConfig.referenceTrajectory.points();
    if (points == nullptr || points->IsEmpty()) {
        throw std::runtime_error("Cannot sample an empty ReferenceTrajectory.");
    }

    int closestIndex = points->GetLength();
    double closestDistanceSquared = 0.0;
    double lastNonTerminalTime = points->GetFirst().time;

    for (int i = 0; i < points->GetLength(); ++i) {
        if (isTerminalPhase(points->Get(i).phase)) {
            continue;
        }

        lastNonTerminalTime = points->Get(i).time;
        const double distanceSquared =
            (points->Get(i).positionWorld - currentPositionWorld).normSquared();
        if (closestIndex == points->GetLength() || distanceSquared < closestDistanceSquared) {
            closestDistanceSquared = distanceSquared;
            closestIndex = i;
        }
    }

    if (closestIndex == points->GetLength()) {
        return points->GetFirst();
    }

    const double targetTime = std::min(
        points->Get(closestIndex).time + std::max(0.0, lookaheadTime),
        lastNonTerminalTime);
    ReferenceTrajectoryPoint reference = mConfig.referenceTrajectory.sampleByTime(targetTime);

    if (isTerminalPhase(reference.phase)) {
        reference = mConfig.referenceTrajectory.sampleByTime(lastNonTerminalTime);
        if (isTerminalPhase(reference.phase)) {
            reference = points->Get(closestIndex);
        }
    }

    return reference;
}

math::Vector3 TrajectoryTracker::clampHorizontalAcceleration(
    const math::Vector3& acceleration,
    double maxHorizontalAcceleration,
    const math::Vector3& localUp) const {
    if (maxHorizontalAcceleration <= 0.0) {
        return math::dot(acceleration, localUp) * localUp;
    }
    const math::Vector3 verticalAcceleration = math::dot(acceleration, localUp) * localUp;
    const math::Vector3 horizontalAcceleration = acceleration - verticalAcceleration;
    const double magnitude = horizontalAcceleration.norm();
    if (magnitude <= maxHorizontalAcceleration || magnitude <= 1.0e-12) {
        return acceleration;
    }
    return verticalAcceleration + horizontalAcceleration * (maxHorizontalAcceleration / magnitude);
}

math::Vector3 TrajectoryTracker::clampDirectionToTilt(
    const math::Vector3& forceWorld,
    double maxTiltRad,
    const math::Vector3& localUp) const {
    const double verticalMagnitude = math::dot(forceWorld, localUp);
    if (!forceWorld.isFinite() || forceWorld.norm() <= 1.0e-12 || verticalMagnitude <= 0.0) {
        return localUp;
    }

    const math::Vector3 horizontalForce = forceWorld - verticalMagnitude * localUp;
    const double horizontalMagnitude = horizontalForce.norm();
    const double maxHorizontalMagnitude = std::tan(maxTiltRad) * verticalMagnitude;

    if (horizontalMagnitude <= maxHorizontalMagnitude || horizontalMagnitude <= 1.0e-12) {
        return forceWorld.normalized();
    }

    const double scale = maxHorizontalMagnitude / horizontalMagnitude;
    return (verticalMagnitude * localUp + scale * horizontalForce).normalized();
}

math::Vector3 TrajectoryTracker::plannedAttitudeDirectionWorld(
    const ReferenceTrajectoryPoint& reference,
    const math::Vector3& forceDirectionWorld,
    double maxTiltRad,
    const math::Vector3& localUp) const {
    if (!reference.hasPlannedThrustDirectionWorld ||
        !reference.plannedThrustDirectionWorld.isFinite() ||
        reference.plannedThrustDirectionWorld.norm() <= 1.0e-12) {
        return forceDirectionWorld;
    }

    math::Vector3 plannedDirection =
        clampDirectionToTilt(reference.plannedThrustDirectionWorld, maxTiltRad, localUp);

    const math::Vector3 plannedHorizontal =
        plannedDirection - math::dot(plannedDirection, localUp) * localUp;
    const math::Vector3 forceHorizontal =
        forceDirectionWorld - math::dot(forceDirectionWorld, localUp) * localUp;
    const math::Vector3 horizontalDirection =
        plannedHorizontal.norm() > 1.0e-12
            ? plannedHorizontal.normalized()
            : normalizedOrFallback(forceHorizontal, stableHorizontalFallback(localUp));

    const double plannedTilt = directionTiltRad(plannedDirection, localUp);
    const double maxPitchCorrection =
        std::max(0.0, mConfig.plannedAttitudeMaxPitchCorrectionRad);
    const double minProfileTilt = std::max(0.0, plannedTilt - maxPitchCorrection);
    const double maxProfileTilt = std::min(maxTiltRad, plannedTilt + maxPitchCorrection);

    if (mConfig.plannedAttitudeUseForceTiltMagnitude) {
        const double forceTilt = directionTiltRad(forceDirectionWorld, localUp);
        const double targetTilt = math::clamp(
            forceTilt,
            minProfileTilt,
            maxProfileTilt);

        plannedDirection = directionWithTilt(horizontalDirection, targetTilt, localUp);
    }

    double correctionBlend =
        math::clamp(mConfig.plannedAttitudeForceCorrectionBlend, 0.0, 1.0);
    if (reference.phase == DescentPhase::Braking) {
        correctionBlend *= math::clamp(
            mConfig.plannedAttitudeBrakingForceCorrectionBlendScale,
            0.0,
            1.0);
    }
    const double maxCorrection = std::max(0.0, mConfig.plannedAttitudeMaxForceCorrectionRad);
    if (correctionBlend <= 0.0 || maxCorrection <= 0.0) {
        return plannedDirection;
    }

    const double forceAngle =
        std::acos(math::clampUnit(math::dot(plannedDirection.normalized(), forceDirectionWorld.normalized())));
    const double correctionAngle = std::min(maxCorrection, forceAngle * correctionBlend);
    plannedDirection = rotateDirectionToward(
        plannedDirection,
        forceDirectionWorld,
        correctionAngle);

    return constrainDirectionToTiltBand(
        plannedDirection,
        minProfileTilt,
        maxProfileTilt,
        localUp,
        horizontalDirection);
}

} // namespace lunar::control
