#pragma once

#include "math/Matrix3.hpp"
#include "physics/rocket/Engine.hpp"
#include "physics/rocket/Lander.hpp"
#include "physics/rocket/LanderParameters.hpp"
#include "physics/rocket/RcsSystem.hpp"

namespace lunar::vehicle {

// Штатный тензор инерции аппарата в Body frame.
// Используется: vehicle DefaultLander.cpp defaultLander.
math::Matrix3 defaultInertiaBody(const physics::LanderParameters& parameters = {});
// Штатный главный двигатель из набора LanderParameters.
// Используется: vehicle DefaultLander.cpp defaultLander, tests core_smoke_tests.cpp testVehicleRcsAndEngineCommands.
physics::MainEngine defaultMainEngine(const physics::LanderParameters& parameters = {});
// Штатная RCS-система из восьми сопел.
// Используется: vehicle DefaultLander.cpp defaultLander, simulation RealtimeSimulation.cpp RealtimeSimulation.
physics::RcsSystem defaultRcsSystem(const physics::LanderParameters& parameters = {});
// Полностью собранный физический lander с двигателями, RCS и контактной геометрией.
// Используется: tests core_smoke_tests.cpp testVehicleRcsAndEngineCommands.
physics::Lander defaultLander(const physics::LanderParameters& parameters = {});

} // namespace lunar::vehicle
