#pragma once

#include "core/sequence/Sequence.hpp"
#include "math/Vector3.hpp"
#include "physics/rocket/Lander.hpp"
#include "world/Geometry.hpp"

namespace lunar::vehicle {

// Генерирует визуальные примитивы lander-а по его физической модели.
// Используется: simulation RealtimeSimulation.cpp initializeWorldObjects.
core::Sequence<world::GeometryPrimitive>* landerGeometryPrimitives(
    const physics::Lander& lander);
// То же, но с явно переданными контактными точками ног.
// Используется: vehicle LanderGeometryPrimitives.cpp landerGeometryPrimitives.
core::Sequence<world::GeometryPrimitive>* landerGeometryPrimitives(
    const physics::Lander& lander,
    const core::Sequence<math::Vector3>* landingContactPointsBody);
// То же, но еще учитывает нормали footpad-ов, когда аппарат уже поставлен на рельеф.
// Используется: simulation RealtimeSimulation.cpp updateWorldObjects.
core::Sequence<world::GeometryPrimitive>* landerGeometryPrimitives(
    const physics::Lander& lander,
    const core::Sequence<math::Vector3>* landingContactPointsBody,
    const core::Sequence<math::Vector3>* landingContactNormalsBody);

} // namespace lunar::vehicle
