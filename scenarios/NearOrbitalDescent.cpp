#include "scenarios/NearOrbitalDescent.hpp"

#include "control/LandingAutopilot.hpp"
#include "control/TrajectoryTracker.hpp"
#include "math/Matrix3.hpp"
#include "math/Quaternion.hpp"
#include "physics/rocket/LanderParameters.hpp"
#include "physics/PhysicalConstants.hpp"
#include "scenarios/AutoPdiTrajectoryPlanner.hpp"
#include "scenarios/PdiReferenceTrajectory.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace lunar::scenarios {
namespace {

math::Vector3 projectOntoPlane(
    const math::Vector3& vector,
    const math::Vector3& normal)
{
    return vector - math::dot(vector, normal) * normal;
}

math::Vector3 normalizedOrFallback(
    const math::Vector3& vector,
    const math::Vector3& fallback)
{
    const double length = vector.norm();
    if (length <= 1.0e-12) {
        return fallback.normalized();
    }

    return vector / length;
}

math::Quaternion orientationFromBodyYAndForwardHint(
    const math::Vector3& bodyYLocal,
    const math::Vector3& forwardHintLocal,
    const math::Vector3& fallbackForwardLocal)
{
    // Начальная ориентация задается не yaw/pitch/roll, а физическим смыслом:
    // Ось Body +Y совпадает с плановым направлением тяги, Body +Z старается смотреть по скорости.
    // Используется: scenarios NearOrbitalDescent.cpp makePdiInitialState.
    const math::Vector3 bodyY = bodyYLocal.normalized();
    math::Vector3 bodyZCandidate = projectOntoPlane(forwardHintLocal, bodyY);

    if (!bodyZCandidate.isFinite() || bodyZCandidate.norm() <= 1.0e-12) {
        bodyZCandidate = projectOntoPlane(fallbackForwardLocal, bodyY);
    }
    if (!bodyZCandidate.isFinite() || bodyZCandidate.norm() <= 1.0e-12) {
        bodyZCandidate = projectOntoPlane(math::Vector3::unitZ(), bodyY);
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

math::Vector3 plannedInitialThrustAxisLocal(const PdiReferenceKnot& entry)
{
    // На первом knot-е thrust axis наклоняем против горизонтальной скорости:
    // так стартовая поза соответствует началу торможения, а не “вертикальному столбу”.
    // Используется: scenarios NearOrbitalDescent.cpp makePdiInitialState.
    const double plannedTilt = entry.hasPlannedAttitudeTiltRad
        ? entry.plannedAttitudeTiltRad
        : entry.maxTiltRad;
    const math::Vector3 horizontalVelocity{
        entry.localVelocity.x,
        0.0,
        entry.localVelocity.z
    };
    const math::Vector3 retrogradeHorizontal =
        normalizedOrFallback(-horizontalVelocity, math::Vector3{-1.0, 0.0, 0.0});

    return (
        std::cos(plannedTilt) * math::Vector3::unitY() +
        std::sin(plannedTilt) * retrogradeHorizontal
    ).normalized();
}

physics::RigidBodyState makePdiInitialState(
    const LandingSiteFrame& siteFrame,
    const PdiReferenceKnot& entry)
{
    // Начальное состояние создается из локального PDI-knot-а, а не руками в World:
    // так позиция, скорость и ориентация всегда согласованы с landing site frame.
    // Используется: scenarios NearOrbitalDescent.cpp makeNearOrbitalDescentScenario.
    const math::Vector3 horizontalVelocity{
        entry.localVelocity.x,
        0.0,
        entry.localVelocity.z
    };
    const math::Quaternion localBodyToLocal =
        orientationFromBodyYAndForwardHint(
            plannedInitialThrustAxisLocal(entry),
            horizontalVelocity,
            math::Vector3::unitZ());

    physics::RigidBodyState state;
    state.positionWorld = localToWorldPosition(siteFrame, entry.localPosition);
    state.velocityWorld = localToWorldVector(siteFrame, entry.localVelocity);
    state.orientationBodyToWorld = localBodyToWorldOrientation(siteFrame, localBodyToLocal);
    state.angularVelocityBody = math::Vector3::zero();
    state.mass = physics::PhysicalConstants::initialMass;

    return state;
}

PdiReferenceKnot makeNearOrbitalInitialKnot()
{
    PdiReferenceKnot knot;
    knot.time = 0.0;
    knot.localPosition = {-50000.0, 8500.0, 3000.0};
    knot.localVelocity = {220.0, -20.0, -22.0};
    knot.localAcceleration = math::Vector3::zero();
    knot.phase = control::DescentPhase::Braking;
    knot.maxTiltRad = math::degToRad(45.0);
    knot.hasPlannedAttitudeTiltRad = true;
    knot.plannedAttitudeTiltRad = math::degToRad(42.0);
    return knot;
}

double gravityMagnitudeAt(
    const physics::EnvironmentConfig& environmentConfig,
    const math::Vector3& positionWorld)
{
    const math::Vector3 radiusVector =
        positionWorld - environmentConfig.moonTransform.positionWorld;
    const double radius = radiusVector.norm();
    if (radius <= 0.0) {
        throw std::runtime_error("Near-orbital PDI requires a positive Moon-center distance.");
    }
    return environmentConfig.moonBody.gravitationalParameter / (radius * radius);
}

double horizontalNorm(const math::Vector3& value)
{
    return std::sqrt(value.x * value.x + value.z * value.z);
}

double simulationMaxTimeForPlan(const AutoPdiTrajectoryPlan& autoPlan)
{
    const double durationMarginFactor = 1.20;
    const double fixedMarginSeconds = 30.0;
    return durationMarginFactor * autoPlan.diagnostics.totalDuration + fixedMarginSeconds;
}

AutoPdiPlannerConfig autoPdiPlannerConfigFor(
    const NearOrbitalDescentScenario& scenario,
    const physics::LanderParameters& landerParameters)
{
    // Планировщик получает только те параметры аппарата, которые влияют на
    // достижимую длительность/ускорения: сухая масса, тяга, Isp и локальная гравитация.
    // Используется: scenarios NearOrbitalDescent.cpp makeNearOrbitalAutoPdiTrajectoryPlan.
    AutoPdiPlannerConfig autoPlannerConfig;
    autoPlannerConfig.dryMass = landerParameters.dryMass;
    autoPlannerConfig.mainEngineMaxThrust = landerParameters.mainEngineMaxThrust;
    autoPlannerConfig.mainEngineIsp = landerParameters.mainEngineIsp;
    autoPlannerConfig.gravityEstimate =
        gravityMagnitudeAt(scenario.environmentConfig, scenario.initialState.positionWorld);
    return autoPlannerConfig;
}

const PdiReferenceKnot& requiredKnot(
    const AutoPdiTrajectoryPlan& autoPlan,
    std::size_t index,
    const char* name)
{
    if (autoPlan.plan.profile.knots == nullptr ||
        autoPlan.plan.profile.knots->GetLength() <= static_cast<int>(index)) {
        throw std::runtime_error(
            std::string("Near-orbital PDI plan is missing ") + name + " knot.");
    }

    return autoPlan.plan.profile.knots->Get(static_cast<int>(index));
}

double positiveSpan(double end, double start, const char* name)
{
    const double span = end - start;
    if (span <= 0.0) {
        throw std::runtime_error(
            std::string("Near-orbital PDI plan requires positive ") + name + ".");
    }

    return span;
}

double maxTiltRad(const AutoPdiTrajectoryPlan& autoPlan)
{
    double result = 0.0;
    for (int i = 0; i < autoPlan.plan.profile.knots->GetLength(); ++i) {
        const PdiReferenceKnot& knot = autoPlan.plan.profile.knots->Get(i);
        result = std::max(result, knot.maxTiltRad);
    }
    return result;
}

double maxPlannedTiltRad(const AutoPdiTrajectoryPlan& autoPlan)
{
    double result = 0.0;
    for (int i = 0; i < autoPlan.plan.profile.knots->GetLength(); ++i) {
        const PdiReferenceKnot& knot = autoPlan.plan.profile.knots->Get(i);
        if (knot.hasPlannedAttitudeTiltRad) {
            result = std::max(result, knot.plannedAttitudeTiltRad);
        }
    }
    return result > 0.0 ? result : maxTiltRad(autoPlan);
}

void configureNearOrbitalTrajectoryTracker(
    control::TrajectoryTrackerConfig& tracker,
    const AutoPdiTrajectoryPlan& autoPlan)
{
    // Коэффициенты трекера выводятся из возможностей сгенерированного PDI-плана:
    // чем больше безопасное ускорение и ожидаемая ошибка, тем мягче/жестче коррекция.
    // Используется: scenarios NearOrbitalDescent.cpp makeNearOrbitalDescentRealtimeConfig.
    const PdiReferenceKnot& approach = requiredKnot(autoPlan, 2, "approach");
    const PdiReferenceKnot& preCapture = requiredKnot(autoPlan, 3, "pre-capture");
    const PdiReferenceKnot& verticalCapture =
        requiredKnot(autoPlan, 4, "vertical-capture");
    const PdiReferenceKnot& terminalEntry =
        requiredKnot(autoPlan, 5, "terminal-entry");
    const PdiReferenceKnot& touchdown = requiredKnot(autoPlan, 6, "touchdown");

    const AutoPdiPlannerDiagnostics& diagnostics = autoPlan.diagnostics;
    const double expectedPositionError =
        std::max(30.0, 0.015 * diagnostics.initialRange);
    const double expectedVelocityError =
        std::max(2.0, 0.010 * diagnostics.initialHorizontalSpeed);
    const double approachHorizontalSpeed = horizontalNorm(approach.localVelocity);
    const double preCaptureHorizontalSpeed = horizontalNorm(preCapture.localVelocity);
    const double preCaptureRange = horizontalNorm(preCapture.localPosition);
    const double terminalSegmentDuration =
        positiveSpan(touchdown.time, terminalEntry.time, "terminal segment duration");
    const double verticalCaptureAltitude = verticalCapture.localPosition.y;
    const double terminalEntryAltitude = terminalEntry.localPosition.y;
    const double approachToPreCaptureAltitudeDrop =
        positiveSpan(
            approach.localPosition.y,
            preCapture.localPosition.y,
            "approach-to-pre-capture altitude drop");
    const double verticalCaptureToTerminalAltitudeDrop =
        positiveSpan(
            verticalCaptureAltitude,
            terminalEntryAltitude,
            "vertical-capture-to-terminal altitude drop");

    tracker.referenceTrajectory = autoPlan.plan.referenceTrajectory;
    tracker.useElapsedTimeProgress = true;
    tracker.lookaheadTime =
        math::clamp(terminalSegmentDuration / 14.0, 3.0, 8.0);

    tracker.positionGain =
        diagnostics.safeHorizontalAcceleration / expectedPositionError;
    tracker.velocityGain =
        diagnostics.safeHorizontalAcceleration / expectedVelocityError;

    tracker.verticalCaptureReferenceAltitudeM =
        0.5 * (approach.localPosition.y + preCapture.localPosition.y);
    tracker.verticalCaptureReferenceHorizontalSpeedMps =
        preCaptureHorizontalSpeed +
        0.25 * (approachHorizontalSpeed - preCaptureHorizontalSpeed);
    tracker.verticalCaptureReferenceAltitudeBlendBandM =
        0.5 * approachToPreCaptureAltitudeDrop;
    tracker.verticalCaptureReferenceHorizontalSpeedBlendBandMps =
        std::max(1.0, (approachHorizontalSpeed - preCaptureHorizontalSpeed) / 3.0);
    tracker.verticalCapturePositionGain =
        diagnostics.safeVerticalAcceleration /
        std::max(1.0, 0.18 * tracker.verticalCaptureReferenceAltitudeBlendBandM);
    tracker.verticalCaptureVelocityGain =
        diagnostics.safeVerticalAcceleration /
        std::max(0.5, std::abs(terminalEntry.localVelocity.y));

    tracker.terminalPositionGain =
        diagnostics.safeVerticalAcceleration /
        std::max(1.0, 0.5 * terminalEntryAltitude);
    tracker.terminalVelocityGain =
        diagnostics.safeVerticalAcceleration /
        std::max(0.5, std::abs(touchdown.localVelocity.y));

    tracker.maxHorizontalAcceleration = diagnostics.maxHorizontalAcceleration;
    tracker.maxVerticalAcceleration = diagnostics.maxUpwardVerticalAcceleration;
    tracker.terminalArmRangeM = std::max(2.0, 0.10 * preCaptureRange);
    tracker.terminalArmAltitudeM =
        terminalEntryAltitude + 0.25 * verticalCaptureToTerminalAltitudeDrop;
    tracker.terminalArmHorizontalSpeedMps =
        std::max(1.0, preCaptureHorizontalSpeed);
}

void configureNearOrbitalAttitudePolicy(
    control::LandingAutopilotConfig& autopilot,
    const AutoPdiTrajectoryPlan& autoPlan,
    const physics::LanderParameters& landerParameters)
{
    // Политика ориентации связывает плановый профиль с реальными RCS-возможностями.
    // Коэффициенты считаются от доступного момента, чтобы настройки масштабировались с аппаратом.
    // Используется: scenarios NearOrbitalDescent.cpp makeNearOrbitalDescentRealtimeConfig.
    const PdiReferenceKnot& terminalEntry =
        requiredKnot(autoPlan, 5, "terminal-entry");
    const PdiReferenceKnot& touchdown = requiredKnot(autoPlan, 6, "touchdown");
    const double terminalSegmentDuration =
        positiveSpan(touchdown.time, terminalEntry.time, "terminal segment duration");
    const double maximumTilt = maxTiltRad(autoPlan);
    const double maximumPlannedTilt = maxPlannedTiltRad(autoPlan);
    const double tiltTorqueAuthority =
        2.0 * landerParameters.rcsMaxThrust * landerParameters.rcsVerticalArm;
    const double yawTorqueAuthority =
        4.0 * landerParameters.rcsMaxThrust * landerParameters.rcsHorizontalArm;

    autopilot.trajectoryTracker.usePlannedAttitudeProfile = true;
    autopilot.trajectoryTracker.plannedAttitudeUseForceTiltMagnitude = false;
    autopilot.trajectoryTracker.plannedAttitudeMaxPitchCorrectionRad =
        math::clamp(0.55 * maximumPlannedTilt, math::degToRad(8.0), 0.75 * maximumTilt);
    autopilot.trajectoryTracker.plannedAttitudeForceCorrectionBlend =
        math::clamp(1.0 - autoPlan.diagnostics.hoverThrottleRatio, 0.25, 0.65);
    autopilot.trajectoryTracker.plannedAttitudeBrakingForceCorrectionBlendScale =
        math::clamp(
            autoPlan.diagnostics.safeHorizontalAcceleration /
                autoPlan.diagnostics.maxHorizontalAcceleration,
            0.0,
            1.0);
    autopilot.trajectoryTracker.plannedAttitudeMaxForceCorrectionRad =
        std::max(
            autopilot.trajectoryTracker.plannedAttitudeMaxPitchCorrectionRad,
            0.65 * maximumTilt);

    autopilot.gimbal.maxCommandedGimbalAngle =
        std::min(landerParameters.mainEngineMaxGimbalAngle,
                 0.10 * landerParameters.mainEngineMaxGimbalAngle);

    autopilot.attitude.maxAttitudeErrorRad =
        math::clamp(0.20 * maximumTilt, math::degToRad(4.0), math::degToRad(12.0));
    autopilot.attitude.maxDesiredAngularRateRadPerSec =
        math::clamp(
            autopilot.attitude.maxAttitudeErrorRad /
                std::max(1.0, terminalSegmentDuration / 40.0),
            math::degToRad(3.0),
            math::degToRad(7.0));

    autopilot.attitude.tiltProportionalGain =
        0.65 * tiltTorqueAuthority / autopilot.attitude.maxAttitudeErrorRad;
    autopilot.attitude.angularRateDampingGain =
        0.75 * tiltTorqueAuthority /
        autopilot.attitude.maxDesiredAngularRateRadPerSec;
    autopilot.attitude.yawProportionalGain =
        0.08 * yawTorqueAuthority / autopilot.attitude.maxAttitudeErrorRad;
    autopilot.attitude.yawRateDampingGain =
        0.24 * yawTorqueAuthority /
        autopilot.attitude.maxDesiredAngularRateRadPerSec;
    autopilot.maxDesiredAttitudeSlewRateRadPerSec =
        0.55 * autopilot.attitude.maxDesiredAngularRateRadPerSec;
}

} // namespace

NearOrbitalDescentScenario makeNearOrbitalDescentScenario(
    physics::EnvironmentConfig environmentConfig)
{
    const LandingSiteFrame siteFrame = makeSphericalLandingSiteFrame(
        environmentConfig,
        math::Vector3::unitX());

    const physics::RigidBodyState state =
        makePdiInitialState(siteFrame, makeNearOrbitalInitialKnot());

    return NearOrbitalDescentScenario{
        environmentConfig,
        siteFrame,
        siteFrame.originWorld,
        state
    };
}

AutoPdiTrajectoryPlan makeNearOrbitalAutoPdiTrajectoryPlan(
    physics::EnvironmentConfig environmentConfig,
    const physics::LanderParameters& landerParameters)
{
    const NearOrbitalDescentScenario scenario =
        makeNearOrbitalDescentScenario(environmentConfig);
    return planAutoPdiTrajectory(
        scenario.landingSiteFrame,
        scenario.initialState,
        autoPdiPlannerConfigFor(scenario, landerParameters));
}

simulation::RealtimeSimulationConfig makeNearOrbitalDescentRealtimeConfig(
    physics::EnvironmentConfig environmentConfig)
{
    // Финальная фабрика сценария: сначала строим физическую сцену, потом PDI-план,
    // затем переносим его в autopilot config и выставляем maxTime с запасом.
    // Используется: bindings PyLunarModule.cpp PYBIND11_MODULE, visual simulation.py make_config_for_scenario.
    const NearOrbitalDescentScenario scenario =
        makeNearOrbitalDescentScenario(environmentConfig);

    simulation::RealtimeSimulationConfig config;
    config.environmentConfig = scenario.environmentConfig;
    config.targetWorld = scenario.targetWorld;
    config.initialState = scenario.initialState;
    const AutoPdiTrajectoryPlan autoPlan =
        planAutoPdiTrajectory(
            scenario.landingSiteFrame,
            scenario.initialState,
            autoPdiPlannerConfigFor(scenario, config.landerParameters));
    config.maxTime = simulationMaxTimeForPlan(autoPlan);

    config.autopilotConfig.guidanceProfileName = "NearOrbital";
    configureNearOrbitalTrajectoryTracker(
        config.autopilotConfig.trajectoryTracker,
        autoPlan);
    configureNearOrbitalAttitudePolicy(
        config.autopilotConfig,
        autoPlan,
        config.landerParameters);

    return config;
}

} // namespace lunar::scenarios
