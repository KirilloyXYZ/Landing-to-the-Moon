#pragma once

#include "math/MathUtils.hpp"
#include "math/Matrix3.hpp"
#include "math/Vector3.hpp"
#include "physics/PhysicalConstants.hpp"

namespace lunar::physics {

// Набор чисел, из которых собирается штатный lander: удобно менять массу,
// тягу, RCS и инерцию без правки конструкторов низкого уровня.
// Используется: vehicle DefaultLander.cpp defaultLander, scenarios NearOrbitalDescent.cpp makeNearOrbitalDescentRealtimeConfig.
struct LanderParameters {
    double initialMass = PhysicalConstants::initialMass;
    double dryMass = PhysicalConstants::dryMass;

    double mainEngineMinThrust = PhysicalConstants::mainEngineMinThrust;
    double mainEngineMaxThrust = PhysicalConstants::mainEngineMaxThrust;
    double mainEngineIsp = PhysicalConstants::mainEngineIsp;
    double mainEngineMaxGimbalAngle = math::degToRad(15.0);
    math::Vector3 mainEnginePositionBody{0.0, -2.0, 0.0};

    double rcsMaxThrust = PhysicalConstants::rcsMaxThrust;
    double rcsIsp = PhysicalConstants::rcsIsp;
    double rcsHorizontalArm = PhysicalConstants::rcsHorizontalArm;
    double rcsVerticalArm = PhysicalConstants::rcsVerticalArm;

    math::Matrix3 inertiaBody = math::Matrix3::diagonal(3125.0, 2250.0, 3125.0);
};

} // namespace lunar::physics
