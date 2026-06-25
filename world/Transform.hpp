#pragma once

#include "math/Quaternion.hpp"
#include "math/Vector3.hpp"

namespace lunar::world {

// Положение, ориентация и масштаб объекта в World frame.
// Используется: world WorldObject.hpp WorldObject, simulation RealtimeSimulation.cpp updateWorldObjects, visual scene.py update.
struct Transform {
    math::Vector3 positionWorld;
    math::Quaternion orientationBodyToWorld = math::Quaternion::identity();
    math::Vector3 scale{1.0, 1.0, 1.0};

    static Transform identity() {
        return Transform{};
    }

    bool isFinite() const {
        return positionWorld.isFinite() &&
               orientationBodyToWorld.isFinite() &&
               scale.isFinite();
    }
};

} // namespace lunar::world
