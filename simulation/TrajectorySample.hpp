#pragma once

#include "control/DescentPhase.hpp"
#include "math/Vector3.hpp"

namespace lunar::simulation {

// Одна точка фактической или опорной траектории: кроме позиции хранит скорость,
// время и фазу, чтобы визуал мог красить линию по смысловым участкам спуска.
// Используется: simulation RealtimeSimulation.cpp recordTrajectoryPointIfNeeded, simulation VisualTelemetry.cpp makeVisualTelemetry, visual overlays.py TrajectoryRenderer.render.
struct TrajectorySample {
    math::Vector3 positionWorld;
    math::Vector3 velocityWorld;
    double time = 0.0;
    control::DescentPhase phase = control::DescentPhase::Braking;
};

} // namespace lunar::simulation
