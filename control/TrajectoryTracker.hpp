#pragma once

#include "control/DescentPhase.hpp"
#include "control/GuidanceLaw.hpp"
#include "control/ReferenceTrajectory.hpp"
#include "math/MathUtils.hpp"
#include "math/Quaternion.hpp"
#include "math/Vector3.hpp"
#include "physics/Environment.hpp"
#include "physics/RigidBodyState.hpp"

namespace lunar::control {

struct TrajectoryTrackerConfig {
    ReferenceTrajectory referenceTrajectory;

    double lookaheadTime = 6.0;
    bool useElapsedTimeProgress = false;
    double positionGain = 0.00030;
    double velocityGain = 0.62;
    double verticalCapturePositionGain = 0.0040;
    double verticalCaptureVelocityGain = 0.90;
    double verticalCaptureReferenceAltitudeM = 200.0;
    double verticalCaptureReferenceHorizontalSpeedMps = 5.0;
    double verticalCaptureReferenceAltitudeBlendBandM = 0.0;
    double verticalCaptureReferenceHorizontalSpeedBlendBandMps = 0.0;
    double terminalPositionGain = 0.018;
    double terminalVelocityGain = 1.05;

    double maxHorizontalAcceleration = 2.35;
    double maxVerticalAcceleration = 2.40;
    bool preventDownwardThrustCommand = false;
    double minUpwardSpecificForce = 0.0;
    bool usePlannedAttitudeProfile = false;
    bool plannedAttitudeUseForceTiltMagnitude = false;
    double plannedAttitudeMaxPitchCorrectionRad = math::degToRad(35.0);
    double plannedAttitudeForceCorrectionBlend = 0.0;
    double plannedAttitudeBrakingForceCorrectionBlendScale = 1.0;
    double plannedAttitudeMaxForceCorrectionRad = math::degToRad(10.0);
    double defaultMaxTiltRad = math::degToRad(45.0);
    double attitudeForwardMinHorizontalSpeedMps = 1.0;
    double attitudeReferenceForwardMinHorizontalSpeedMps = 0.5;

    double terminalArmRangeM = 120.0;
    double terminalArmAltitudeM = 160.0;
    double terminalArmHorizontalSpeedMps = 8.0;
};

class TrajectoryTracker {
public:
    explicit TrajectoryTracker(TrajectoryTrackerConfig config = {});

    bool hasReferenceTrajectory() const;
    const ReferenceTrajectory& referenceTrajectory() const;

    ReferenceTrajectoryPoint currentReference(
        const physics::RigidBodyState& state,
        const physics::Environment& environment,
        double elapsedTime = 0.0) const;

    DescentPhase currentPhase(
        const physics::RigidBodyState& state,
        const physics::Environment& environment,
        double elapsedTime = 0.0) const;

    GuidanceCommand guidanceCommand(
        const physics::RigidBodyState& state,
        const physics::Environment& environment,
        double elapsedTime = 0.0) const;

private:
    math::Vector3 desiredAccelerationForReference(
        const physics::RigidBodyState& state,
        const physics::Environment& environment,
        const ReferenceTrajectoryPoint& reference) const;

    math::Vector3 desiredThrustAxisForReference(
        const physics::RigidBodyState& state,
        const physics::Environment& environment,
        const ReferenceTrajectoryPoint& reference,
        const math::Vector3& rawDesiredForceWorld) const;

    math::Quaternion desiredAttitudeForCommand(
        const physics::RigidBodyState& state,
        const physics::Environment& environment,
        const ReferenceTrajectoryPoint& reference,
        const math::Vector3& desiredThrustAxisWorld) const;

    ReferenceTrajectoryPoint progressReference(
        const physics::RigidBodyState& state,
        const physics::Environment& environment,
        double elapsedTime) const;

    bool terminalSegmentArmed(
        const physics::RigidBodyState& state,
        const physics::Environment& environment) const;

    ReferenceTrajectoryPoint nonTerminalReferenceByTime(double referenceTime) const;

    ReferenceTrajectoryPoint nonTerminalReference(
        const math::Vector3& currentPositionWorld,
        double lookaheadTime) const;

    math::Vector3 clampHorizontalAcceleration(
        const math::Vector3& acceleration,
        double maxHorizontalAcceleration,
        const math::Vector3& localUp) const;

    math::Vector3 clampDirectionToTilt(
        const math::Vector3& forceWorld,
        double maxTiltRad,
        const math::Vector3& localUp) const;

    math::Vector3 plannedAttitudeDirectionWorld(
        const ReferenceTrajectoryPoint& reference,
        const math::Vector3& forceDirectionWorld,
        double maxTiltRad,
        const math::Vector3& localUp) const;

    TrajectoryTrackerConfig mConfig;
};

} // namespace lunar::control
