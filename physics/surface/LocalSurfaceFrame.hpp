#pragma once

#include "math/Vector3.hpp"

namespace lunar::physics {

// Локальная система поверхности в конкретной точке: up/east/north плюс
// высота и разложение скорости на вертикальную/горизонтальную части.
// Используется: physics LandingChecker.cpp computeMetrics, control TrajectoryTracker.cpp guidanceCommand, simulation VisualTelemetry.cpp makeVisualTelemetry.
struct LocalSurfaceFrame {
    math::Vector3 up = math::Vector3::unitY();
    math::Vector3 east = math::Vector3::unitX();
    math::Vector3 north = math::Vector3::unitZ();

    double height = 0.0;
    double verticalSpeed = 0.0;

    math::Vector3 horizontalVelocity = math::Vector3::zero();
    double horizontalSpeed = 0.0;
};

} // namespace lunar::physics
