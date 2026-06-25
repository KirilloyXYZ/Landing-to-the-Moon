#pragma once

#include <cmath>

namespace lunar::world {

// Физические параметры небесного тела: радиус для визуального диска/поверхности
// и гравитационный параметр для расчета притяжения.
// Используется: physics Environment.hpp EnvironmentConfig, visual celestial.py sky_bodies_from_telemetry.
struct CelestialBody {
    double radiusM = 0.0;
    double gravitationalParameter = 0.0;

    bool isFinite() const {
        return std::isfinite(radiusM) &&
               std::isfinite(gravitationalParameter) &&
               radiusM > 0.0 &&
               gravitationalParameter > 0.0;
    }
};

inline CelestialBody defaultMoonBody() {
    return CelestialBody{1'737'400.0, 4.9048695e12};
}

inline CelestialBody defaultEarthBody() {
    return CelestialBody{6'371'000.0, 3.986004418e14};
}

inline CelestialBody defaultSunBody() {
    return CelestialBody{696'340'000.0, 1.32712440018e20};
}

} // namespace lunar::world
