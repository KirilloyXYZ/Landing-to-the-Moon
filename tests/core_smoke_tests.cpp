#include "control/DescentPhase.hpp"
#include "math/MathUtils.hpp"
#include "physics/rocket/Engine.hpp"
#include "physics/surface/LunarTerrain.hpp"
#include "physics/PhysicalConstants.hpp"
#include "physics/rocket/RcsSystem.hpp"
#include "scenarios/NearOrbitalDescent.hpp"
#include "simulation/RealtimeSimulation.hpp"
#include "tests/TestUtils.hpp"
#include "vehicle/DefaultLander.hpp"
#include "vehicle/LanderApi.hpp"
#include "world/GeometryMesh.hpp"
#include "world/World.hpp"

#include <cmath>
#include <cstddef>
#include <iostream>
#include <stdexcept>
#include <utility>

namespace {

using lunar::math::Vector3;
using lunar::tests::requireClose;
using lunar::tests::requireVectorClose;

void requireFiniteVector(const Vector3& value, const char* name) {
    if (!value.isFinite()) {
        throw std::runtime_error(std::string(name) + " must be finite.");
    }
}

void testVehicleRcsAndEngineCommands() {
    const auto lander = lunar::vehicle::defaultLander();
    const lunar::vehicle::LanderApi api{lander};

    if (api.rcsSystem().size() !=
        static_cast<std::size_t>(lunar::physics::PhysicalConstants::rcsCount)) {
        throw std::runtime_error("Default lander should expose the physical RCS layout.");
    }

    auto commands = lander.rcsSystem().zeroCommands();
    lander.rcsSystem().addMode(commands, lunar::physics::RcsMode::RollPositive, 25.0);
    const Vector3 rcsTorque = lander.rcsSystem().torqueBody(commands);
    if (rcsTorque.norm() <= 0.0) {
        throw std::runtime_error("RCS roll command should create torque.");
    }
    if (lander.rcsSystem().propellantMassFlow(
            commands,
            lunar::physics::PhysicalConstants::standardGravity) <= 0.0) {
        lunar::core::DeleteSequence(commands);
        throw std::runtime_error("Active RCS commands should consume propellant.");
    }
    lunar::core::DeleteSequence(commands);

    const auto& engine = lander.mainEngine();
    requireClose(
        engine.clampThrust(engine.maxThrust() * 2.0),
        engine.maxThrust(),
        1.0e-12,
        "main engine max clamp");
    requireVectorClose(
        engine.thrustDirectionBody(0.0, 0.0),
        Vector3::unitY(),
        1.0e-12,
        "main engine neutral direction");
}

void testWorldAndTerrainDataAreRenderable() {
    lunar::world::GeometryPrimitive body;
    body.name = "body";
    body.type = lunar::world::GeometryPrimitiveType::Box;
    body.material = "lander_body";
    body.dimensions = {1.0, 2.0, 3.0, 0.0};
    lunar::world::populateGeometryPrimitiveMesh(body);
    if (!body.isFinite() || !body.hasRenderMesh()) {
        throw std::runtime_error("Box primitive should generate a finite render mesh.");
    }

    lunar::world::World world;
    auto& object = world.createObject("Lander", lunar::world::ObjectKind::Rocket);
    auto* geometry = lunar::core::MakeSequence<lunar::world::GeometryPrimitive>();
    geometry->Append(body);
    object.setGeometry(geometry);
    const auto snapshot = world.snapshot(12.0);
    if (snapshot.objects->GetLength() != 1 ||
        snapshot.objects->GetFirst().geometry->IsEmpty() ||
        !snapshot.objects->GetFirst().geometry->GetFirst().hasRenderMesh()) {
        throw std::runtime_error("World snapshot should carry renderable geometry.");
    }

    lunar::physics::LunarTerrainConfig terrainConfig;
    terrainConfig.patchRadiusM = 200.0;
    terrainConfig.reliefStrengthM = 4.0;
    terrainConfig.craterCount = 4;
    lunar::physics::ProceduralLunarTerrain terrain{terrainConfig};
    lunar::physics::ProceduralLunarTerrain sameSeedTerrain{terrainConfig};
    const double sampledHeight = terrain.heightAt(31.0, -17.0);
    (void)terrain.normalAt(-9.0, 22.0);
    requireClose(
        terrain.heightAt(31.0, -17.0),
        sampledHeight,
        1.0e-12,
        "terrain height should not depend on query order");
    requireClose(
        sameSeedTerrain.heightAt(31.0, -17.0),
        sampledHeight,
        1.0e-12,
        "terrain seed should reproduce the same height");
    const auto patch = lunar::physics::generateTerrainMeshPatch(terrain, 0.0, 0.0, 40.0, 4);
    if (patch.positionsLocal->GetLength() != 25 ||
        patch.normalsLocal->GetLength() != patch.positionsLocal->GetLength() ||
        patch.indices->IsEmpty()) {
        throw std::runtime_error("Terrain patch should contain a small renderable grid.");
    }
    for (int i = 0; i < patch.normalsLocal->GetLength(); ++i) {
        const Vector3& normal = patch.normalsLocal->Get(i);
        requireFiniteVector(normal, "terrain normal");
        if (normal.norm() < 0.5) {
            throw std::runtime_error("Terrain normals should be normalized enough for rendering.");
        }
    }
}

void testNearOrbitalPlanAndTelemetryStayRich() {
    const auto autoPlan = lunar::scenarios::makeNearOrbitalAutoPdiTrajectoryPlan();
    if (autoPlan.plan.profile.knots->GetLength() < 7 ||
        autoPlan.plan.referenceTrajectory.points()->GetLength() < 100) {
        throw std::runtime_error("Near-orbital PDI should generate a rich reference trajectory.");
    }

    double previousTime = -1.0;
    for (int i = 0; i < autoPlan.plan.profile.knots->GetLength(); ++i) {
        const auto& knot = autoPlan.plan.profile.knots->Get(i);
        if (!(knot.time > previousTime) ||
            !knot.localPosition.isFinite() ||
            !knot.localVelocity.isFinite()) {
            throw std::runtime_error("PDI knots should be ordered and finite.");
        }
        previousTime = knot.time;
    }

    auto config = lunar::scenarios::makeNearOrbitalDescentRealtimeConfig();
    config.timeStep = 1.0 / 60.0;
    lunar::simulation::RealtimeSimulation simulation{config};
    auto telemetry = simulation.telemetry();
    if (telemetry.descentPhase != lunar::control::DescentPhase::Braking ||
        telemetry.guidanceProfileName != "NearOrbital" ||
        telemetry.referenceTrajectorySamples->GetLength() < 100 ||
        telemetry.rcsJets->GetLength() != lunar::physics::PhysicalConstants::rcsCount) {
        throw std::runtime_error("Initial telemetry should expose the planned near-orbital scene.");
    }

    for (int i = 0; i < 12; ++i) {
        telemetry = simulation.step();
    }
    if (!(telemetry.time > 0.0) ||
        telemetry.mass > config.initialState.mass ||
        telemetry.trajectorySamples->IsEmpty() ||
        telemetry.worldSnapshot.objects->IsEmpty()) {
        throw std::runtime_error("Realtime simulation should step with finite visual telemetry.");
    }
    requireFiniteVector(
        Vector3{
            telemetry.actualAccelerationWorld[0],
            telemetry.actualAccelerationWorld[1],
            telemetry.actualAccelerationWorld[2]},
        "actual acceleration");
}

void testSequenceOwningDtosCopyAndMoveDeeply() {
    lunar::physics::ActuatorCommand command =
        lunar::physics::ActuatorCommand::zero(2);
    command.rcsThrustsN->Set(0, 12.0);
    lunar::physics::ActuatorCommand commandCopy = command;
    command.rcsThrustsN->Set(0, 24.0);
    requireClose(
        commandCopy.rcsThrustsN->Get(0),
        12.0,
        1.0e-12,
        "ActuatorCommand deep copy");

    lunar::physics::LunarTerrainConfig terrainConfig;
    terrainConfig.craterCount = 2;
    lunar::physics::ProceduralLunarTerrain terrain{terrainConfig};
    auto patch = lunar::physics::generateTerrainMeshPatch(
        terrain,
        0.0,
        0.0,
        10.0,
        2);
    const auto patchCopy = patch;
    if (patchCopy.positionsLocal == patch.positionsLocal ||
        patchCopy.indices == patch.indices) {
        throw std::runtime_error("TerrainMeshPatch copy must own cloned sequences.");
    }

    auto config = lunar::scenarios::makeNearOrbitalDescentRealtimeConfig();
    lunar::simulation::RealtimeSimulation simulation{config};
    auto telemetry = simulation.telemetry();
    auto telemetryCopy = telemetry;
    if (telemetryCopy.trajectorySamples == telemetry.trajectorySamples ||
        telemetryCopy.rcsJets == telemetry.rcsJets ||
        telemetryCopy.worldSnapshot.objects == telemetry.worldSnapshot.objects) {
        throw std::runtime_error("VisualTelemetry copy must own cloned sequences.");
    }

    auto* copiedJets = telemetryCopy.rcsJets;
    lunar::simulation::VisualTelemetry movedTelemetry = std::move(telemetryCopy);
    if (movedTelemetry.rcsJets != copiedJets ||
        telemetryCopy.rcsJets != nullptr) {
        throw std::runtime_error("VisualTelemetry move must transfer sequence ownership.");
    }
}

} // namespace

int main() {
    testVehicleRcsAndEngineCommands();
    testWorldAndTerrainDataAreRenderable();
    testNearOrbitalPlanAndTelemetryStayRich();
    testSequenceOwningDtosCopyAndMoveDeeply();

    std::cout << "Core smoke tests passed.\n";
    return 0;
}
