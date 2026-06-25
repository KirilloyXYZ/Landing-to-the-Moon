#pragma once

#include "math/Quaternion.hpp"
#include "math/Vector3.hpp"
#include "physics/Environment.hpp"

namespace lunar::scenarios {

// Локальная система посадочного участка: origin на поверхности Луны,
// up наружу от центра, east/north по касательной плоскости как имена осей в коде.
// Используется: scenarios NearOrbitalDescent.cpp makePdiInitialState, scenarios PdiReferenceTrajectory.cpp makeWorldPoint.
struct LandingSiteFrame {
    math::Vector3 originWorld;
    math::Vector3 up;
    math::Vector3 east;
    math::Vector3 north;
};

// Строит посадочную систему координат на сферической Луне по направлению от центра.
// Используется: scenarios NearOrbitalDescent.cpp makeNearOrbitalDescentScenario.
LandingSiteFrame makeSphericalLandingSiteFrame(
    const physics::EnvironmentConfig& environmentConfig,
    const math::Vector3& landingSiteDirectionWorld);

// Переводит локальную позицию PDI в World frame с учетом origin участка.
// Используется: scenarios NearOrbitalDescent.cpp makePdiInitialState, scenarios PdiReferenceTrajectory.cpp makeWorldPoint.
math::Vector3 localToWorldPosition(
    const LandingSiteFrame& frame,
    const math::Vector3& localPosition);

// Переводит локальный вектор PDI в World frame без добавления origin.
// Используется: scenarios NearOrbitalDescent.cpp makePdiInitialState, scenarios PdiReferenceTrajectory.cpp makeWorldPoint.
math::Vector3 localToWorldVector(
    const LandingSiteFrame& frame,
    const math::Vector3& localVector);

// Переводит world-позицию обратно в координаты посадочного участка.
// Используется: scenarios AutoPdiTrajectoryPlanner.cpp validateInitialState.
math::Vector3 worldToLocalPosition(
    const LandingSiteFrame& frame,
    const math::Vector3& worldPosition);

// Переводит world-вектор в локальные оси посадочного участка.
// Используется: scenarios AutoPdiTrajectoryPlanner.cpp validateInitialState.
math::Vector3 worldToLocalVector(
    const LandingSiteFrame& frame,
    const math::Vector3& worldVector);

// Переводит ориентацию Body->Local в ориентацию Body->World.
// Используется: scenarios NearOrbitalDescent.cpp makePdiInitialState.
math::Quaternion localBodyToWorldOrientation(
    const LandingSiteFrame& frame,
    const math::Quaternion& localBodyToLocal);

} // namespace lunar::scenarios
