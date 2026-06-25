#pragma once

#include "control/DescentPhase.hpp"
#include "control/LandingAutopilot.hpp"
#include "core/sequence/SequenceHelpers.hpp"
#include "physics/rocket/ActuatorCommand.hpp"
#include "physics/Environment.hpp"
#include "physics/rocket/Lander.hpp"
#include "physics/rocket/LandingLegContact.hpp"
#include "physics/rocket/LandingTypes.hpp"
#include "physics/RigidBodyState.hpp"
#include "simulation/TrajectorySample.hpp"
#include "world/World.hpp"

#include <array>
#include <string>

namespace lunar::simulation {

// Один RCS-джет уже в форме, удобной для визуала: положение/направление
// в Body и World frame плюс фактическая доля тяги.
// Используется: simulation VisualTelemetry.cpp makeVisualTelemetry, visual scene.py update, bindings PyLunarModule.cpp PYBIND11_MODULE.
struct VisualRcsJet {
    std::array<double, 3> positionBody{};
    std::array<double, 3> directionBody{};
    std::array<double, 3> positionWorld{};
    std::array<double, 3> directionWorld{};
    double thrust = 0.0;
    double thrustRatio = 0.0;
    bool active = false;
};

// Снимок всего, что Python должен увидеть в кадре: физика, guidance,
// посадочные контакты, пыль, траектории и world snapshot собраны в один DTO.
// Используется: simulation RealtimeSimulation.cpp telemetry, visual simulation.py interpolate_telemetry, visual main.py main.
struct VisualTelemetry {
    VisualTelemetry() = default;
    ~VisualTelemetry();
    VisualTelemetry(const VisualTelemetry& other);
    VisualTelemetry& operator=(const VisualTelemetry& other);
    VisualTelemetry(VisualTelemetry&& other) noexcept;
    VisualTelemetry& operator=(VisualTelemetry&& other) noexcept;

    double time = 0.0;
    std::array<double, 3> positionWorld{};
    std::array<double, 3> velocityWorld{};
    std::array<double, 4> orientationBodyToWorld{};
    std::array<double, 9> rotationMatrixBodyToWorldRowMajor{};

    std::array<double, 16> modelMatrixBodyToWorldColumnMajor{};
    std::array<double, 3> angularVelocityBody{};

    double mass = 0.0;
    double dryMass = 0.0;
    double fuelMass = 0.0;
    double fuelFraction = 0.0;

    double mainEngineThrust = 0.0;
    double mainEngineThrustRatio = 0.0;
    double gimbalThetaRad = 0.0;
    double gimbalPhiRad = 0.0;
    std::array<double, 3> mainEngineNozzleWorld{};
    std::array<double, 3> mainEngineDirectionWorld{};
    std::array<double, 3> mainEngineThrustVectorWorld{};
    std::array<double, 3> thrustVectorWorld{};
    std::array<double, 3> velocityVectorWorld{};
    std::array<double, 3> actualBodyUpWorld{};
    std::array<double, 3> actualAccelerationWorld{};

    bool hasGuidanceCommand = false;
    std::array<double, 3> desiredAccelerationWorld{};
    std::array<double, 3> desiredForceWorld{};
    std::array<double, 3> desiredThrustAxisWorld{};
    double desiredMainEngineThrust = 0.0;
    double desiredMainEngineThrustRatio = 0.0;
    double commandedTiltAngle = 0.0;
    double actualBodyUpToDesiredThrustAxisAngle = 0.0;
    double mainEngineToDesiredForceAngle = 0.0;
    bool mainEngineThrustSaturated = false;
    double maxRcsThrustRatio = 0.0;
    bool rcsSaturated = false;

    bool hasCurrentReference = false;
    double referenceTime = 0.0;
    std::array<double, 3> referencePositionWorld{};
    std::array<double, 3> referenceVelocityWorld{};
    std::array<double, 3> referenceAccelerationWorld{};
    control::DescentPhase referencePhase = control::DescentPhase::Braking;
    std::string referencePhaseName;
    double referenceMaxTiltRad = 0.0;
    bool referenceHasPlannedThrustDirectionWorld = false;
    std::array<double, 3> referencePlannedThrustDirectionWorld{};
    std::array<double, 3> positionErrorWorld{};
    std::array<double, 3> velocityErrorWorld{};
    double positionErrorNorm = 0.0;
    double velocityErrorNorm = 0.0;

    double altitude = 0.0;
    double centerOfMassAltitude = 0.0;
    double gearAltitude = 0.0;
    double verticalSpeed = 0.0;
    double horizontalSpeed = 0.0;
    double totalSpeed = 0.0;
    double distanceToTarget = 0.0;
    double tiltAngle = 0.0;
    double angularSpeed = 0.0;

    std::array<double, 3> targetWorld{};

    std::array<double, 3> visualOriginWorld{};
    std::array<double, 3> visualEastWorld{};
    std::array<double, 3> visualUpWorld{};
    std::array<double, 3> visualNorthWorld{};

    double terrainHeightAtLander = 0.0;
    std::array<double, 3> terrainNormalAtLander{};
    double terrainHeightAtTarget = 0.0;
    std::array<double, 3> terrainNormalAtTarget{};

    std::string guidanceProfileName;
    core::Sequence<std::array<double, 3>>* landingContactPointsBody =
        core::MakeSequence<std::array<double, 3>>();
    core::Sequence<std::array<double, 3>>* landingContactPointsWorld =
        core::MakeSequence<std::array<double, 3>>();
    int feetInContactCount = 0;
    double minFootClearanceM = 0.0;
    double maxLegCompressionM = 0.0;
    double maxContactForceN = 0.0;
    std::array<double, 3> contactNormalWorld{};
    std::array<double, 3> contactForceWorld{};
    std::array<double, 3> contactTorqueBody{};
    bool contactForceLimitExceeded = false;
    bool contactCompressionLimitExceeded = false;
    bool firstContact = false;
    bool settling = false;

    bool dustActive = false;
    double dustIntensity = 0.0;
    std::array<double, 3> dustOriginWorld{};
    std::array<double, 3> dustDirectionWorld{};
    double dustRadiusM = 0.0;
    double dustSourceRadiusM = 0.0;
    double dustSheetSpeedMps = 0.0;
    double dustMaxRadiusM = 0.0;
    double dustLayerHeightM = 0.0;
    double dustDecayRate = 0.0;
    double dustPlumeGroundDistanceM = 0.0;
    double dustTerrainRoughness = 0.0;
    bool dustEngineOn = false;
    double dustTouchdownBurst = 0.0;

    physics::LandingStatus landingStatus = physics::LandingStatus::Flying;
    std::string landingStatusName;
    control::DescentPhase descentPhase = control::DescentPhase::Braking;
    std::string descentPhaseName;
    bool touchdown = false;
    bool hasFuelRemaining = true;

    core::Sequence<TrajectorySample>* trajectorySamples =
        core::MakeSequence<TrajectorySample>();
    core::Sequence<TrajectorySample>* referenceTrajectorySamples =
        core::MakeSequence<TrajectorySample>();
    core::Sequence<double>* rcsThrustsN =
        core::MakeSequence<double>();
    core::Sequence<VisualRcsJet>* rcsJets =
        core::MakeSequence<VisualRcsJet>();

    world::WorldSnapshot worldSnapshot;
};

const char* visualLandingStatusName(physics::LandingStatus status);

// Собирает VisualTelemetry из внутренних C++ объектов, не меняя саму симуляцию.
// Используется: simulation RealtimeSimulation.cpp telemetry, bindings PyLunarModule.cpp PYBIND11_MODULE.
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
    const physics::LandingLegContactState& contactState);

} // namespace lunar::simulation
