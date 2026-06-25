#pragma once

#include "world/CelestialBody.hpp"

namespace lunar::physics {

// Базовые числа штатного аппарата и интегратора. Это не “магия симуляции”,
// а дефолты, из которых собираются LanderParameters и RealtimeSimulationConfig.
// Используется: physics LanderParameters.hpp LanderParameters, simulation RealtimeSimulation.hpp RealtimeSimulationConfig, scenarios AutoPdiTrajectoryPlanner.hpp AutoPdiPlannerConfig.
struct PhysicalConstants {
    // Земное g0 нужно только для формулы расхода топлива Isp*g0.
    // Лунная гравитация считается отдельно через Environment::gravityAt(position).
    inline static const double standardGravity = 9.80665;

    inline static const double initialMass = 1500.0;
    inline static const double dryMass = 900.0;

    inline static const double mainEngineMaxThrust = 4500.0;
    inline static const double mainEngineMinThrust = 0.0;
    // Удельный импульс главного двигателя, секунды. Это эффективность, не время работы.
    inline static const double mainEngineIsp = 300.0;

    inline static const double rcsMaxThrust = 100.0;
    inline static const double rcsIsp = 220.0;
    inline static const int rcsCount = 8;
    inline static const double rcsHorizontalArm = 1.5;
    inline static const double rcsVerticalArm = 1.5;

    // Базовый шаг физического интегратора.
    inline static const double defaultTimeStep = 0.01;
};

inline double defaultMoonSurfaceGravity() {
    const world::CelestialBody moon = world::defaultMoonBody();
    return moon.gravitationalParameter / (moon.radiusM * moon.radiusM);
}

} // namespace lunar::physics
