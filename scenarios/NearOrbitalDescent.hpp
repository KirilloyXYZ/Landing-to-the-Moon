#pragma once

#include "math/Vector3.hpp"
#include "physics/Environment.hpp"
#include "physics/rocket/LanderParameters.hpp"
#include "scenarios/AutoPdiTrajectoryPlanner.hpp"
#include "physics/RigidBodyState.hpp"
#include "scenarios/LandingSiteFrame.hpp"
#include "simulation/RealtimeSimulation.hpp"

namespace lunar::scenarios {

// Собранная стартовая сцена near-orbital descent: Луна, посадочная система
// координат, цель и начальное состояние аппарата.
// Используется: scenarios NearOrbitalDescent.cpp makeNearOrbitalAutoPdiTrajectoryPlan, scenarios NearOrbitalDescent.cpp makeNearOrbitalDescentRealtimeConfig.
struct NearOrbitalDescentScenario {
    physics::EnvironmentConfig environmentConfig;
    LandingSiteFrame landingSiteFrame;
    math::Vector3 targetWorld;
    physics::RigidBodyState initialState;
};

// Создает геометрию сценария без сборки realtime simulation config.
// Используется: scenarios NearOrbitalDescent.cpp makeNearOrbitalAutoPdiTrajectoryPlan, scenarios NearOrbitalDescent.cpp makeNearOrbitalDescentRealtimeConfig.
NearOrbitalDescentScenario makeNearOrbitalDescentScenario(
    physics::EnvironmentConfig environmentConfig = {});

// Возвращает только автоматически построенный PDI-план для near-orbital старта.
// Используется: tests core_smoke_tests.cpp testNearOrbitalPlanAndTelemetryStayRich.
AutoPdiTrajectoryPlan makeNearOrbitalAutoPdiTrajectoryPlan(
    physics::EnvironmentConfig environmentConfig = {},
    const physics::LanderParameters& landerParameters = {});

// Полная сборка realtime config: состояние, terrain, lander и autopilot.
// Используется: bindings PyLunarModule.cpp PYBIND11_MODULE, visual simulation.py make_config_for_scenario, tests core_smoke_tests.cpp testNearOrbitalPlanAndTelemetryStayRich.
simulation::RealtimeSimulationConfig makeNearOrbitalDescentRealtimeConfig(
    physics::EnvironmentConfig environmentConfig = {});

} // namespace lunar::scenarios
