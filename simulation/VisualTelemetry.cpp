#include "simulation/VisualTelemetry.hpp"

#include "math/Quaternion.hpp"
#include "physics/ForceTorque.hpp"
#include "physics/PhysicalConstants.hpp"
#include "simulation/DustEmissionModel.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <utility>

namespace lunar::simulation {
namespace {

void moveTelemetryValueFields(
    VisualTelemetry& destination,
    VisualTelemetry& source) noexcept {
#define LUNAR_MOVE_FIELD(field) destination.field = std::move(source.field)
    LUNAR_MOVE_FIELD(time);
    LUNAR_MOVE_FIELD(positionWorld);
    LUNAR_MOVE_FIELD(velocityWorld);
    LUNAR_MOVE_FIELD(orientationBodyToWorld);
    LUNAR_MOVE_FIELD(rotationMatrixBodyToWorldRowMajor);
    LUNAR_MOVE_FIELD(modelMatrixBodyToWorldColumnMajor);
    LUNAR_MOVE_FIELD(angularVelocityBody);
    LUNAR_MOVE_FIELD(mass);
    LUNAR_MOVE_FIELD(dryMass);
    LUNAR_MOVE_FIELD(fuelMass);
    LUNAR_MOVE_FIELD(fuelFraction);
    LUNAR_MOVE_FIELD(mainEngineThrust);
    LUNAR_MOVE_FIELD(mainEngineThrustRatio);
    LUNAR_MOVE_FIELD(gimbalThetaRad);
    LUNAR_MOVE_FIELD(gimbalPhiRad);
    LUNAR_MOVE_FIELD(mainEngineNozzleWorld);
    LUNAR_MOVE_FIELD(mainEngineDirectionWorld);
    LUNAR_MOVE_FIELD(mainEngineThrustVectorWorld);
    LUNAR_MOVE_FIELD(thrustVectorWorld);
    LUNAR_MOVE_FIELD(velocityVectorWorld);
    LUNAR_MOVE_FIELD(actualBodyUpWorld);
    LUNAR_MOVE_FIELD(actualAccelerationWorld);
    LUNAR_MOVE_FIELD(hasGuidanceCommand);
    LUNAR_MOVE_FIELD(desiredAccelerationWorld);
    LUNAR_MOVE_FIELD(desiredForceWorld);
    LUNAR_MOVE_FIELD(desiredThrustAxisWorld);
    LUNAR_MOVE_FIELD(desiredMainEngineThrust);
    LUNAR_MOVE_FIELD(desiredMainEngineThrustRatio);
    LUNAR_MOVE_FIELD(commandedTiltAngle);
    LUNAR_MOVE_FIELD(actualBodyUpToDesiredThrustAxisAngle);
    LUNAR_MOVE_FIELD(mainEngineToDesiredForceAngle);
    LUNAR_MOVE_FIELD(mainEngineThrustSaturated);
    LUNAR_MOVE_FIELD(maxRcsThrustRatio);
    LUNAR_MOVE_FIELD(rcsSaturated);
    LUNAR_MOVE_FIELD(hasCurrentReference);
    LUNAR_MOVE_FIELD(referenceTime);
    LUNAR_MOVE_FIELD(referencePositionWorld);
    LUNAR_MOVE_FIELD(referenceVelocityWorld);
    LUNAR_MOVE_FIELD(referenceAccelerationWorld);
    LUNAR_MOVE_FIELD(referencePhase);
    LUNAR_MOVE_FIELD(referencePhaseName);
    LUNAR_MOVE_FIELD(referenceMaxTiltRad);
    LUNAR_MOVE_FIELD(referenceHasPlannedThrustDirectionWorld);
    LUNAR_MOVE_FIELD(referencePlannedThrustDirectionWorld);
    LUNAR_MOVE_FIELD(positionErrorWorld);
    LUNAR_MOVE_FIELD(velocityErrorWorld);
    LUNAR_MOVE_FIELD(positionErrorNorm);
    LUNAR_MOVE_FIELD(velocityErrorNorm);
    LUNAR_MOVE_FIELD(altitude);
    LUNAR_MOVE_FIELD(centerOfMassAltitude);
    LUNAR_MOVE_FIELD(gearAltitude);
    LUNAR_MOVE_FIELD(verticalSpeed);
    LUNAR_MOVE_FIELD(horizontalSpeed);
    LUNAR_MOVE_FIELD(totalSpeed);
    LUNAR_MOVE_FIELD(distanceToTarget);
    LUNAR_MOVE_FIELD(tiltAngle);
    LUNAR_MOVE_FIELD(angularSpeed);
    LUNAR_MOVE_FIELD(targetWorld);
    LUNAR_MOVE_FIELD(visualOriginWorld);
    LUNAR_MOVE_FIELD(visualEastWorld);
    LUNAR_MOVE_FIELD(visualUpWorld);
    LUNAR_MOVE_FIELD(visualNorthWorld);
    LUNAR_MOVE_FIELD(terrainHeightAtLander);
    LUNAR_MOVE_FIELD(terrainNormalAtLander);
    LUNAR_MOVE_FIELD(terrainHeightAtTarget);
    LUNAR_MOVE_FIELD(terrainNormalAtTarget);
    LUNAR_MOVE_FIELD(guidanceProfileName);
    LUNAR_MOVE_FIELD(feetInContactCount);
    LUNAR_MOVE_FIELD(minFootClearanceM);
    LUNAR_MOVE_FIELD(maxLegCompressionM);
    LUNAR_MOVE_FIELD(maxContactForceN);
    LUNAR_MOVE_FIELD(contactNormalWorld);
    LUNAR_MOVE_FIELD(contactForceWorld);
    LUNAR_MOVE_FIELD(contactTorqueBody);
    LUNAR_MOVE_FIELD(contactForceLimitExceeded);
    LUNAR_MOVE_FIELD(contactCompressionLimitExceeded);
    LUNAR_MOVE_FIELD(firstContact);
    LUNAR_MOVE_FIELD(settling);
    LUNAR_MOVE_FIELD(dustActive);
    LUNAR_MOVE_FIELD(dustIntensity);
    LUNAR_MOVE_FIELD(dustOriginWorld);
    LUNAR_MOVE_FIELD(dustDirectionWorld);
    LUNAR_MOVE_FIELD(dustRadiusM);
    LUNAR_MOVE_FIELD(dustSourceRadiusM);
    LUNAR_MOVE_FIELD(dustSheetSpeedMps);
    LUNAR_MOVE_FIELD(dustMaxRadiusM);
    LUNAR_MOVE_FIELD(dustLayerHeightM);
    LUNAR_MOVE_FIELD(dustDecayRate);
    LUNAR_MOVE_FIELD(dustPlumeGroundDistanceM);
    LUNAR_MOVE_FIELD(dustTerrainRoughness);
    LUNAR_MOVE_FIELD(dustEngineOn);
    LUNAR_MOVE_FIELD(dustTouchdownBurst);
    LUNAR_MOVE_FIELD(landingStatus);
    LUNAR_MOVE_FIELD(landingStatusName);
    LUNAR_MOVE_FIELD(descentPhase);
    LUNAR_MOVE_FIELD(descentPhaseName);
    LUNAR_MOVE_FIELD(touchdown);
    LUNAR_MOVE_FIELD(hasFuelRemaining);
#undef LUNAR_MOVE_FIELD
}

} // namespace

VisualTelemetry::~VisualTelemetry() {
    core::DeleteSequence(landingContactPointsBody);
    core::DeleteSequence(landingContactPointsWorld);
    core::DeleteSequence(trajectorySamples);
    core::DeleteSequence(referenceTrajectorySamples);
    core::DeleteSequence(rcsThrustsN);
    core::DeleteSequence(rcsJets);
}

VisualTelemetry::VisualTelemetry(const VisualTelemetry& other)
    : VisualTelemetry() {
    *this = other;
}

VisualTelemetry& VisualTelemetry::operator=(const VisualTelemetry& other) {
    if (this == &other) {
        return *this;
    }

    std::unique_ptr<core::Sequence<std::array<double, 3>>> contactBody(
        core::CloneSequenceOrEmpty(other.landingContactPointsBody));
    std::unique_ptr<core::Sequence<std::array<double, 3>>> contactWorld(
        core::CloneSequenceOrEmpty(other.landingContactPointsWorld));
    std::unique_ptr<core::Sequence<TrajectorySample>> trajectory(
        core::CloneSequenceOrEmpty(other.trajectorySamples));
    std::unique_ptr<core::Sequence<TrajectorySample>> referenceTrajectory(
        core::CloneSequenceOrEmpty(other.referenceTrajectorySamples));
    std::unique_ptr<core::Sequence<double>> rcsThrusts(
        core::CloneSequenceOrEmpty(other.rcsThrustsN));
    std::unique_ptr<core::Sequence<VisualRcsJet>> jets(
        core::CloneSequenceOrEmpty(other.rcsJets));

#define LUNAR_COPY_FIELD(field) field = other.field
    LUNAR_COPY_FIELD(time);
    LUNAR_COPY_FIELD(positionWorld);
    LUNAR_COPY_FIELD(velocityWorld);
    LUNAR_COPY_FIELD(orientationBodyToWorld);
    LUNAR_COPY_FIELD(rotationMatrixBodyToWorldRowMajor);
    LUNAR_COPY_FIELD(modelMatrixBodyToWorldColumnMajor);
    LUNAR_COPY_FIELD(angularVelocityBody);
    LUNAR_COPY_FIELD(mass);
    LUNAR_COPY_FIELD(dryMass);
    LUNAR_COPY_FIELD(fuelMass);
    LUNAR_COPY_FIELD(fuelFraction);
    LUNAR_COPY_FIELD(mainEngineThrust);
    LUNAR_COPY_FIELD(mainEngineThrustRatio);
    LUNAR_COPY_FIELD(gimbalThetaRad);
    LUNAR_COPY_FIELD(gimbalPhiRad);
    LUNAR_COPY_FIELD(mainEngineNozzleWorld);
    LUNAR_COPY_FIELD(mainEngineDirectionWorld);
    LUNAR_COPY_FIELD(mainEngineThrustVectorWorld);
    LUNAR_COPY_FIELD(thrustVectorWorld);
    LUNAR_COPY_FIELD(velocityVectorWorld);
    LUNAR_COPY_FIELD(actualBodyUpWorld);
    LUNAR_COPY_FIELD(actualAccelerationWorld);
    LUNAR_COPY_FIELD(hasGuidanceCommand);
    LUNAR_COPY_FIELD(desiredAccelerationWorld);
    LUNAR_COPY_FIELD(desiredForceWorld);
    LUNAR_COPY_FIELD(desiredThrustAxisWorld);
    LUNAR_COPY_FIELD(desiredMainEngineThrust);
    LUNAR_COPY_FIELD(desiredMainEngineThrustRatio);
    LUNAR_COPY_FIELD(commandedTiltAngle);
    LUNAR_COPY_FIELD(actualBodyUpToDesiredThrustAxisAngle);
    LUNAR_COPY_FIELD(mainEngineToDesiredForceAngle);
    LUNAR_COPY_FIELD(mainEngineThrustSaturated);
    LUNAR_COPY_FIELD(maxRcsThrustRatio);
    LUNAR_COPY_FIELD(rcsSaturated);
    LUNAR_COPY_FIELD(hasCurrentReference);
    LUNAR_COPY_FIELD(referenceTime);
    LUNAR_COPY_FIELD(referencePositionWorld);
    LUNAR_COPY_FIELD(referenceVelocityWorld);
    LUNAR_COPY_FIELD(referenceAccelerationWorld);
    LUNAR_COPY_FIELD(referencePhase);
    LUNAR_COPY_FIELD(referencePhaseName);
    LUNAR_COPY_FIELD(referenceMaxTiltRad);
    LUNAR_COPY_FIELD(referenceHasPlannedThrustDirectionWorld);
    LUNAR_COPY_FIELD(referencePlannedThrustDirectionWorld);
    LUNAR_COPY_FIELD(positionErrorWorld);
    LUNAR_COPY_FIELD(velocityErrorWorld);
    LUNAR_COPY_FIELD(positionErrorNorm);
    LUNAR_COPY_FIELD(velocityErrorNorm);
    LUNAR_COPY_FIELD(altitude);
    LUNAR_COPY_FIELD(centerOfMassAltitude);
    LUNAR_COPY_FIELD(gearAltitude);
    LUNAR_COPY_FIELD(verticalSpeed);
    LUNAR_COPY_FIELD(horizontalSpeed);
    LUNAR_COPY_FIELD(totalSpeed);
    LUNAR_COPY_FIELD(distanceToTarget);
    LUNAR_COPY_FIELD(tiltAngle);
    LUNAR_COPY_FIELD(angularSpeed);
    LUNAR_COPY_FIELD(targetWorld);
    LUNAR_COPY_FIELD(visualOriginWorld);
    LUNAR_COPY_FIELD(visualEastWorld);
    LUNAR_COPY_FIELD(visualUpWorld);
    LUNAR_COPY_FIELD(visualNorthWorld);
    LUNAR_COPY_FIELD(terrainHeightAtLander);
    LUNAR_COPY_FIELD(terrainNormalAtLander);
    LUNAR_COPY_FIELD(terrainHeightAtTarget);
    LUNAR_COPY_FIELD(terrainNormalAtTarget);
    LUNAR_COPY_FIELD(guidanceProfileName);
    LUNAR_COPY_FIELD(feetInContactCount);
    LUNAR_COPY_FIELD(minFootClearanceM);
    LUNAR_COPY_FIELD(maxLegCompressionM);
    LUNAR_COPY_FIELD(maxContactForceN);
    LUNAR_COPY_FIELD(contactNormalWorld);
    LUNAR_COPY_FIELD(contactForceWorld);
    LUNAR_COPY_FIELD(contactTorqueBody);
    LUNAR_COPY_FIELD(contactForceLimitExceeded);
    LUNAR_COPY_FIELD(contactCompressionLimitExceeded);
    LUNAR_COPY_FIELD(firstContact);
    LUNAR_COPY_FIELD(settling);
    LUNAR_COPY_FIELD(dustActive);
    LUNAR_COPY_FIELD(dustIntensity);
    LUNAR_COPY_FIELD(dustOriginWorld);
    LUNAR_COPY_FIELD(dustDirectionWorld);
    LUNAR_COPY_FIELD(dustRadiusM);
    LUNAR_COPY_FIELD(dustSourceRadiusM);
    LUNAR_COPY_FIELD(dustSheetSpeedMps);
    LUNAR_COPY_FIELD(dustMaxRadiusM);
    LUNAR_COPY_FIELD(dustLayerHeightM);
    LUNAR_COPY_FIELD(dustDecayRate);
    LUNAR_COPY_FIELD(dustPlumeGroundDistanceM);
    LUNAR_COPY_FIELD(dustTerrainRoughness);
    LUNAR_COPY_FIELD(dustEngineOn);
    LUNAR_COPY_FIELD(dustTouchdownBurst);
    LUNAR_COPY_FIELD(landingStatus);
    LUNAR_COPY_FIELD(landingStatusName);
    LUNAR_COPY_FIELD(descentPhase);
    LUNAR_COPY_FIELD(descentPhaseName);
    LUNAR_COPY_FIELD(touchdown);
    LUNAR_COPY_FIELD(hasFuelRemaining);
    LUNAR_COPY_FIELD(worldSnapshot);
#undef LUNAR_COPY_FIELD

    core::ReplaceSequence(landingContactPointsBody, contactBody.release());
    core::ReplaceSequence(landingContactPointsWorld, contactWorld.release());
    core::ReplaceSequence(trajectorySamples, trajectory.release());
    core::ReplaceSequence(referenceTrajectorySamples, referenceTrajectory.release());
    core::ReplaceSequence(rcsThrustsN, rcsThrusts.release());
    core::ReplaceSequence(rcsJets, jets.release());
    return *this;
}

VisualTelemetry::VisualTelemetry(VisualTelemetry&& other) noexcept
    : landingContactPointsBody(other.landingContactPointsBody),
      landingContactPointsWorld(other.landingContactPointsWorld),
      trajectorySamples(other.trajectorySamples),
      referenceTrajectorySamples(other.referenceTrajectorySamples),
      rcsThrustsN(other.rcsThrustsN),
      rcsJets(other.rcsJets),
      worldSnapshot(std::move(other.worldSnapshot)) {
    moveTelemetryValueFields(*this, other);
    other.landingContactPointsBody = nullptr;
    other.landingContactPointsWorld = nullptr;
    other.trajectorySamples = nullptr;
    other.referenceTrajectorySamples = nullptr;
    other.rcsThrustsN = nullptr;
    other.rcsJets = nullptr;
}

VisualTelemetry& VisualTelemetry::operator=(VisualTelemetry&& other) noexcept {
    if (this != &other) {
        moveTelemetryValueFields(*this, other);
        worldSnapshot = std::move(other.worldSnapshot);
        core::DeleteSequence(landingContactPointsBody);
        core::DeleteSequence(landingContactPointsWorld);
        core::DeleteSequence(trajectorySamples);
        core::DeleteSequence(referenceTrajectorySamples);
        core::DeleteSequence(rcsThrustsN);
        core::DeleteSequence(rcsJets);
        landingContactPointsBody = other.landingContactPointsBody;
        landingContactPointsWorld = other.landingContactPointsWorld;
        trajectorySamples = other.trajectorySamples;
        referenceTrajectorySamples = other.referenceTrajectorySamples;
        rcsThrustsN = other.rcsThrustsN;
        rcsJets = other.rcsJets;
        other.landingContactPointsBody = nullptr;
        other.landingContactPointsWorld = nullptr;
        other.trajectorySamples = nullptr;
        other.referenceTrajectorySamples = nullptr;
        other.rcsThrustsN = nullptr;
        other.rcsJets = nullptr;
    }
    return *this;
}

namespace {

std::array<double, 3> toArray(const math::Vector3& value) {
    return {value.x, value.y, value.z};
}

std::array<double, 4> toArray(const math::Quaternion& value) {
    return {value.w, value.x, value.y, value.z};
}

std::array<double, 9> toRowMajorArray(const math::Matrix3& value) {
    return {
        value.m[0][0], value.m[0][1], value.m[0][2],
        value.m[1][0], value.m[1][1], value.m[1][2],
        value.m[2][0], value.m[2][1], value.m[2][2]
    };
}

std::array<double, 16> makeOpenGlColumnMajorModelMatrix(
    const math::Matrix3& rotationBodyToWorld,
    const math::Vector3& translationWorld) {
    // Python/ModernGL ожидает матрицу модели по столбцам, а наша Matrix3 хранится
    // как обычная C++ матрица по строкам. Здесь явно раскладываем переход Body->World.
    // Используется: simulation VisualTelemetry.cpp makeVisualTelemetry, visual simulation.py interpolate_telemetry.
    return {
        rotationBodyToWorld.m[0][0], rotationBodyToWorld.m[1][0], rotationBodyToWorld.m[2][0], 0.0,
        rotationBodyToWorld.m[0][1], rotationBodyToWorld.m[1][1], rotationBodyToWorld.m[2][1], 0.0,
        rotationBodyToWorld.m[0][2], rotationBodyToWorld.m[1][2], rotationBodyToWorld.m[2][2], 0.0,
        translationWorld.x, translationWorld.y, translationWorld.z, 1.0
    };
}

math::Vector3 localTerrainNormalToWorld(
    const physics::LocalSurfaceFrame& frame,
    const math::Vector3& normalLocal) {
    // Нормаль рельефа приходит в локальных осях посадочного участка.
    // Для света, пыли и HUD ее удобнее отдать уже в мировой системе координат.
    // Используется: simulation VisualTelemetry.cpp makeVisualTelemetry.
    const math::Vector3 normalWorld =
        normalLocal.x * frame.east
        + normalLocal.y * frame.up
        + normalLocal.z * frame.north;
    const double length = normalWorld.norm();
    if (length <= 1.0e-12 || !normalWorld.isFinite()) {
        return frame.up;
    }
    return normalWorld / length;
}

double angleBetween(const math::Vector3& a, const math::Vector3& b) {
    const double aLength = a.norm();
    const double bLength = b.norm();
    if (aLength <= 1.0e-12 || bLength <= 1.0e-12 || !a.isFinite() || !b.isFinite()) {
        return 0.0;
    }
    return std::acos(math::clampUnit(math::dot(a / aLength, b / bLength)));
}

double directionTilt(const math::Vector3& direction, const math::Vector3& localUp) {
    return angleBetween(direction, localUp);
}

} // namespace

const char* visualLandingStatusName(physics::LandingStatus status) {
    switch (status) {
    case physics::LandingStatus::Flying: return "Flying";
    case physics::LandingStatus::FirstContact: return "FirstContact";
    case physics::LandingStatus::Settling: return "Settling";
    case physics::LandingStatus::LandedSoft: return "LandedSoft";
    case physics::LandingStatus::LandedHard: return "LandedHard";
    case physics::LandingStatus::TippedOver: return "TippedOver";
    case physics::LandingStatus::Destroyed: return "Destroyed";
    case physics::LandingStatus::OutOfFuel: return "OutOfFuel";
    case physics::LandingStatus::Timeout: return "Timeout";
    }
    return "Unknown";
}

VisualTelemetry makeVisualTelemetry(
    double time,
    const physics::RigidBodyState& state,
    const physics::LandingReport& report,
    const physics::ActuatorCommand& control,
    const physics::Lander& lander,
    const physics::Environment& environment,
    const control::LandingAutopilotConfig& autopilotConfig,
    control::DescentPhase descentPhase,
    const core::Sequence<TrajectorySample>* trajectorySamples,
    const world::WorldSnapshot& worldSnapshot,
    const physics::LandingLegContactState& contactState) {
    // Это единственное место, где внутреннее состояние C++ превращается
    // в стабильный DTO для Python: здесь лучше копировать явно, чем давать
    // визуалу ссылки на живые физические объекты.
    // Используется: simulation RealtimeSimulation.cpp telemetry.
    VisualTelemetry telemetry;

    telemetry.time = time;
    telemetry.positionWorld = toArray(state.positionWorld);
    telemetry.velocityWorld = toArray(state.velocityWorld);
    telemetry.orientationBodyToWorld = toArray(state.orientationBodyToWorld);
    telemetry.angularVelocityBody = toArray(state.angularVelocityBody);

    const math::Matrix3 rotation = state.orientationBodyToWorld.toRotationMatrixBodyToWorld();
    telemetry.rotationMatrixBodyToWorldRowMajor = toRowMajorArray(rotation);
    telemetry.modelMatrixBodyToWorldColumnMajor = makeOpenGlColumnMajorModelMatrix(rotation, state.positionWorld);
    const math::Vector3 actualBodyUpWorld =
        state.orientationBodyToWorld.rotateBodyToWorld(math::Vector3::unitY());
    telemetry.actualBodyUpWorld = toArray(actualBodyUpWorld);

    telemetry.mass = state.mass;
    telemetry.dryMass = lander.dryMass();
    telemetry.fuelMass = state.mass > lander.dryMass() ? state.mass - lander.dryMass() : 0.0;
    telemetry.fuelFraction = telemetry.dryMass < physics::PhysicalConstants::initialMass
        ? telemetry.fuelMass / (physics::PhysicalConstants::initialMass - telemetry.dryMass)
        : 0.0;

    const bool hasUsablePropellant = lander.hasUsablePropellant(state.mass);
    const auto& mainEngine = lander.mainEngine();
    const math::Vector3 mainEngineDirectionBody = mainEngine.thrustDirectionBody(
        control.gimbalThetaRad,
        control.gimbalPhiRad);
    const math::Vector3 mainEngineDirectionWorld =
        state.orientationBodyToWorld.rotateBodyToWorld(mainEngineDirectionBody);
    const math::Vector3 mainEngineForceBody = hasUsablePropellant
        ? mainEngine.forceBody(control.mainThrustN, control.gimbalThetaRad, control.gimbalPhiRad)
        : math::Vector3::zero();
    const math::Vector3 mainEngineForceWorld =
        state.orientationBodyToWorld.rotateBodyToWorld(mainEngineForceBody);
    const math::Vector3 mainEngineNozzleWorld =
        state.positionWorld + state.orientationBodyToWorld.rotateBodyToWorld(mainEngine.positionBody());
    const physics::ForceTorqueResult forceTorque =
        physics::ForceTorqueCalculator{}.compute(state, control, lander);
    const math::Vector3 gravityWorld = environment.gravityAt(state.positionWorld);
    const math::Vector3 totalForceWorld = forceTorque.forceWorld + contactState.totalForceWorld;

    telemetry.mainEngineThrust = mainEngineForceBody.norm();
    telemetry.mainEngineThrustRatio = mainEngine.maxThrust() > 0.0
        ? telemetry.mainEngineThrust / mainEngine.maxThrust()
        : 0.0;
    telemetry.gimbalThetaRad = control.gimbalThetaRad;
    telemetry.gimbalPhiRad = control.gimbalPhiRad;
    telemetry.mainEngineNozzleWorld = toArray(mainEngineNozzleWorld);
    telemetry.mainEngineDirectionWorld = toArray(mainEngineDirectionWorld);
    telemetry.mainEngineThrustVectorWorld = toArray(mainEngineForceWorld);
    telemetry.thrustVectorWorld = toArray(forceTorque.forceWorld);
    telemetry.velocityVectorWorld = telemetry.velocityWorld;
    telemetry.actualAccelerationWorld = toArray(
        state.mass > 0.0 ? gravityWorld + totalForceWorld / state.mass : gravityWorld);

    telemetry.altitude = report.metrics.height;
    telemetry.centerOfMassAltitude = report.metrics.centerOfMassHeight;
    telemetry.gearAltitude = report.metrics.gearHeight;
    telemetry.verticalSpeed = report.metrics.verticalSpeed;
    telemetry.horizontalSpeed = report.metrics.horizontalSpeed;
    telemetry.totalSpeed = report.metrics.totalSpeed;
    telemetry.distanceToTarget = report.metrics.distanceToTarget;
    telemetry.tiltAngle = report.metrics.tiltAngle;
    telemetry.angularSpeed = report.metrics.angularSpeed;

    const math::Vector3 targetWorld = environment.targetWorld();
    telemetry.targetWorld = toArray(targetWorld);
    const physics::LocalSurfaceFrame visualFrame =
        environment.localSurfaceFrame(targetWorld, math::Vector3::zero());
    // visual_* задают локальные оси сцены вокруг посадочной точки. Python
    // использует их для рельефа, камеры, пыли и перевода World -> visual-local.
    // Используется: visual spatial.py world_to_visual_local, visual celestial.py sky_bodies_from_telemetry.
    telemetry.visualOriginWorld = toArray(targetWorld);
    telemetry.visualEastWorld = toArray(visualFrame.east);
    telemetry.visualUpWorld = toArray(visualFrame.up);
    telemetry.visualNorthWorld = toArray(visualFrame.north);

    const math::Vector3 landerLocalDelta = state.positionWorld - targetWorld;
    const double landerTerrainX = math::dot(landerLocalDelta, visualFrame.east);
    const double landerTerrainZ = math::dot(landerLocalDelta, visualFrame.north);
    const math::Vector3 landerTerrainNormalLocal =
        environment.terrainNormal(landerTerrainX, landerTerrainZ);
    const math::Vector3 targetTerrainNormalLocal =
        environment.terrainNormal(0.0, 0.0);

    telemetry.terrainHeightAtLander = environment.terrainHeight(landerTerrainX, landerTerrainZ);
    telemetry.terrainNormalAtLander = toArray(
        localTerrainNormalToWorld(visualFrame, landerTerrainNormalLocal));
    telemetry.terrainHeightAtTarget = environment.terrainHeight(0.0, 0.0);
    telemetry.terrainNormalAtTarget = toArray(
        localTerrainNormalToWorld(visualFrame, targetTerrainNormalLocal));

    telemetry.guidanceProfileName = autopilotConfig.guidanceProfileName;

    control::TrajectoryTracker tracker{autopilotConfig.trajectoryTracker};
    if (tracker.hasReferenceTrajectory()) {
        // Наведение пересчитывается для телеметрии отдельно от основного шага автопилота:
        // визуал получает не только команду, но и текущую ошибку относительно опорной траектории.
        // Используется: visual hud.py draw, visual overlays.py TrajectoryRenderer.render.
        const control::GuidanceCommand guidance =
            tracker.guidanceCommand(state, environment, time);
        const auto frame = environment.localSurfaceFrame(state.positionWorld, state.velocityWorld);

        telemetry.hasGuidanceCommand = true;
        telemetry.desiredAccelerationWorld = toArray(guidance.desiredAccelerationWorld);
        telemetry.desiredForceWorld = toArray(guidance.desiredForceWorld);
        telemetry.desiredThrustAxisWorld = toArray(guidance.desiredThrustAxisWorld);
        telemetry.desiredMainEngineThrust = guidance.desiredForceWorld.norm();
        telemetry.desiredMainEngineThrustRatio = mainEngine.maxThrust() > 0.0
            ? telemetry.desiredMainEngineThrust / mainEngine.maxThrust()
            : 0.0;
        telemetry.commandedTiltAngle =
            directionTilt(guidance.desiredThrustAxisWorld, frame.up);
        telemetry.actualBodyUpToDesiredThrustAxisAngle =
            angleBetween(actualBodyUpWorld, guidance.desiredThrustAxisWorld);
        telemetry.mainEngineToDesiredForceAngle =
            angleBetween(mainEngineForceWorld, guidance.desiredForceWorld);
        telemetry.mainEngineThrustSaturated =
            telemetry.desiredMainEngineThrust > mainEngine.maxThrust() + 1.0e-6 ||
            (telemetry.desiredMainEngineThrust > 1.0e-6 &&
             telemetry.desiredMainEngineThrust < mainEngine.minThrust() - 1.0e-6);

        telemetry.hasCurrentReference = true;
        telemetry.referenceTime = guidance.reference.time;
        telemetry.referencePositionWorld = toArray(guidance.reference.positionWorld);
        telemetry.referenceVelocityWorld = toArray(guidance.reference.velocityWorld);
        telemetry.referenceAccelerationWorld = toArray(guidance.reference.accelerationWorld);
        telemetry.referencePhase = guidance.reference.phase;
        telemetry.referencePhaseName = std::string(control::toString(guidance.reference.phase));
        telemetry.referenceMaxTiltRad = guidance.reference.maxTiltRad;
        telemetry.referenceHasPlannedThrustDirectionWorld =
            guidance.reference.hasPlannedThrustDirectionWorld;
        telemetry.referencePlannedThrustDirectionWorld =
            toArray(guidance.reference.plannedThrustDirectionWorld);
        telemetry.positionErrorWorld = toArray(guidance.positionErrorWorld);
        telemetry.velocityErrorWorld = toArray(guidance.velocityErrorWorld);
        telemetry.positionErrorNorm = guidance.positionErrorNorm;
        telemetry.velocityErrorNorm = guidance.velocityErrorNorm;

        const auto* referencePoints = tracker.referenceTrajectory().points();
        for (int i = 0; i < referencePoints->GetLength(); ++i) {
            const auto& point = referencePoints->Get(i);
            // Опорную траекторию отдаем как samples с phase/time, чтобы линия
            // в визуале сохраняла окраску по фазам PDI.
            // Используется: visual overlays.py TrajectoryRenderer.render.
            telemetry.referenceTrajectorySamples->Append(TrajectorySample{
                point.positionWorld,
                point.velocityWorld,
                point.time,
                point.phase
            });
        }
    }

    const core::Sequence<math::Vector3>* contactPointsBody =
        lander.geometry().landingContactPointsBody();
    for (int i = 0; i < contactPointsBody->GetLength(); ++i) {
        telemetry.landingContactPointsBody->Append(toArray(contactPointsBody->Get(i)));
    }

    std::unique_ptr<core::Sequence<math::Vector3>> contactPointsWorld(
        lander.geometry().landingContactPointsWorld(state));
    for (int i = 0; i < contactPointsWorld->GetLength(); ++i) {
        telemetry.landingContactPointsWorld->Append(toArray(contactPointsWorld->Get(i)));
    }

    telemetry.feetInContactCount = contactState.feetInContactCount;
    telemetry.minFootClearanceM = contactState.minFootClearanceM;
    telemetry.maxLegCompressionM = contactState.maxCompressionM;
    telemetry.maxContactForceN = contactState.maxNormalForceN;
    telemetry.contactNormalWorld = toArray(contactState.averageNormalWorld);
    telemetry.contactForceWorld = toArray(contactState.totalForceWorld);
    telemetry.contactTorqueBody = toArray(contactState.totalTorqueBody);
    telemetry.contactForceLimitExceeded = contactState.forceLimitExceeded;
    telemetry.contactCompressionLimitExceeded = contactState.compressionLimitExceeded;
    telemetry.firstContact = report.status == physics::LandingStatus::FirstContact;
    telemetry.settling = report.status == physics::LandingStatus::Settling;

    const DustEmissionState dust =
        DustEmissionModel{}.compute(
            environment,
            mainEngineNozzleWorld,
            mainEngineDirectionWorld,
            telemetry.mainEngineThrustRatio,
            report.metrics.gearHeight,
            report.status,
            contactState);
    // Пыль в C++ остается параметрической: рендерер сам решает, сколько частиц
    // и слоев рисовать, но физический источник/интенсивность приходят отсюда.
    // Используется: visual scene.py update.
    telemetry.dustActive = dust.active;
    telemetry.dustIntensity = dust.intensity;
    telemetry.dustOriginWorld = toArray(dust.originWorld);
    telemetry.dustDirectionWorld = toArray(dust.directionWorld);
    telemetry.dustRadiusM = dust.radiusM;
    telemetry.dustSourceRadiusM = dust.sourceRadiusM;
    telemetry.dustSheetSpeedMps = dust.sheetSpeedMps;
    telemetry.dustMaxRadiusM = dust.maxRadiusM;
    telemetry.dustLayerHeightM = dust.layerHeightM;
    telemetry.dustDecayRate = dust.decayRate;
    telemetry.dustPlumeGroundDistanceM = dust.plumeGroundDistanceM;
    telemetry.dustTerrainRoughness = dust.terrainRoughness;
    telemetry.dustEngineOn = dust.engineOn;
    telemetry.dustTouchdownBurst = dust.touchdownBurst;

    telemetry.landingStatus = report.status;
    telemetry.landingStatusName = visualLandingStatusName(report.status);
    telemetry.descentPhase = descentPhase;
    telemetry.descentPhaseName = std::string(control::toString(descentPhase));
    telemetry.touchdown = report.touchdown;
    telemetry.hasFuelRemaining = report.hasFuelRemaining;
    core::ReplaceSequence(
        telemetry.rcsThrustsN,
        core::CloneSequenceOrEmpty(control.rcsThrustsN));

    const auto* thrusters = lander.rcsSystem().thrusters();
    for (int i = 0; i < thrusters->GetLength(); ++i) {
        // Телеметрия RCS строится по каждому соплу отдельно, чтобы визуал мог
        // рисовать факел именно из физического сопла, а не из абстрактного момента.
        // Используется: visual scene.py update.
        const auto& thruster = thrusters->Get(i);
        const double commandedThrust =
            control.rcsThrustsN != nullptr && i < control.rcsThrustsN->GetLength()
            ? control.rcsThrustsN->Get(i)
            : 0.0;
        const double actualThrust = hasUsablePropellant ? thruster.clampThrust(commandedThrust) : 0.0;

        VisualRcsJet jet;
        jet.positionBody = toArray(thruster.positionBody());
        jet.directionBody = toArray(thruster.directionBody());
        jet.positionWorld = toArray(
            state.positionWorld + state.orientationBodyToWorld.rotateBodyToWorld(thruster.positionBody()));
        jet.directionWorld = toArray(state.orientationBodyToWorld.rotateBodyToWorld(thruster.directionBody()));
        jet.thrust = actualThrust;
        jet.thrustRatio = thruster.maxThrust() > 0.0 ? actualThrust / thruster.maxThrust() : 0.0;
        jet.active = actualThrust > 1.0e-9;
        telemetry.rcsJets->Append(jet);
        telemetry.maxRcsThrustRatio = std::max(telemetry.maxRcsThrustRatio, jet.thrustRatio);
        if (thruster.maxThrust() > 0.0 && commandedThrust > thruster.maxThrust() + 1.0e-6) {
            telemetry.rcsSaturated = true;
        }
    }

    core::ReplaceSequence(
        telemetry.trajectorySamples,
        core::CloneSequenceOrEmpty(trajectorySamples));
    telemetry.worldSnapshot = worldSnapshot;

    return telemetry;
}

} // namespace lunar::simulation
