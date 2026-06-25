#pragma once

#include "world/GeometryMesh.hpp"
#include "world/ObjectSnapshot.hpp"

#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

namespace lunar::world {

// Объект сцены с transform-ом, типом и опциональной геометрией/небесным телом.
// Используется: world World.hpp createObject, simulation RealtimeSimulation.cpp updateWorldObjects.
class WorldObject final {
public:
    WorldObject()
        : mGeometry(core::MakeSequence<GeometryPrimitive>()) {}

    WorldObject(
        ObjectId id,
        std::string& name,
        ObjectKind kind,
        Transform transform = Transform::identity())
        : mId(id),
          mKind(kind),
          mTransform(transform),
          mGeometry(core::MakeSequence<GeometryPrimitive>()) {
        mName.swap(name);

        if (!mId.isValid()) {
            throw std::runtime_error("WorldObject id must be valid.");
        }
        if (mName.empty()) {
            throw std::runtime_error("WorldObject name must not be empty.");
        }
        if (!mTransform.isFinite()) {
            throw std::runtime_error("WorldObject transform must be finite.");
        }
    }

    ~WorldObject() {
        core::DeleteSequence(mGeometry);
    }

    WorldObject(const WorldObject& other)
        : mId(other.mId),
          mName(other.mName),
          mKind(other.mKind),
          mTransform(other.mTransform),
          mGeometry(core::CloneSequenceOrEmpty(other.mGeometry)),
          mHasCelestialBody(other.mHasCelestialBody),
          mCelestialBody(other.mCelestialBody) {}

    WorldObject& operator=(const WorldObject& other) {
        if (this != &other) {
            WorldObject copy(other);
            swap(copy);
        }
        return *this;
    }

    WorldObject(WorldObject&& other) noexcept
        : mId(other.mId),
          mName(std::move(other.mName)),
          mKind(other.mKind),
          mTransform(other.mTransform),
          mGeometry(other.mGeometry),
          mHasCelestialBody(other.mHasCelestialBody),
          mCelestialBody(other.mCelestialBody) {
        other.mGeometry = nullptr;
    }

    WorldObject& operator=(WorldObject&& other) noexcept {
        if (this != &other) {
            WorldObject moved(std::move(other));
            swap(moved);
        }
        return *this;
    }

    ObjectId id() const {
        return mId;
    }

    void setTransform(Transform transform) {
        if (!transform.isFinite()) {
            throw std::runtime_error("WorldObject transform must be finite.");
        }
        mTransform = transform;
    }

    // Принимает простые примитивы, сразу генерирует им mesh и валидирует результат.
    // Используется: simulation RealtimeSimulation.cpp initializeWorldObjects, simulation RealtimeSimulation.cpp updateWorldObjects.
    void setGeometry(core::Sequence<GeometryPrimitive>* geometry) {
        if (geometry == nullptr) {
            throw std::runtime_error("WorldObject geometry sequence must not be null.");
        }
        std::unique_ptr<core::Sequence<GeometryPrimitive>> ownedGeometry(geometry);
        for (int i = 0; i < ownedGeometry->GetLength(); ++i) {
            GeometryPrimitive& primitive = ownedGeometry->GetMutable(i);
            populateGeometryPrimitiveMesh(primitive);
            if (!primitive.isFinite() || !primitive.hasRenderMesh()) {
                throw std::runtime_error("WorldObject geometry primitive must be finite.");
            }
        }
        core::ReplaceSequence(mGeometry, ownedGeometry.release());
    }

    void setCelestialBody(CelestialBody body) {
        if (!body.isFinite()) {
            throw std::runtime_error("WorldObject celestial body data must be finite and positive.");
        }
        mCelestialBody = body;
        mHasCelestialBody = true;
    }

    // Отдает безопасный снимок без владения внутренними объектами.
    // Используется: world World.hpp snapshot.
    ObjectSnapshot snapshot() const {
        ObjectSnapshot result;
        result.id = mId;
        result.kind = mKind;
        result.name = mName;
        result.transform = mTransform;
        result.active = true;
        core::ReplaceSequence(result.geometry, core::CloneSequenceOrEmpty(mGeometry));
        result.hasCelestialBody = mHasCelestialBody;
        result.celestialBody = mCelestialBody;
        return result;
    }

private:
    void swap(WorldObject& other) noexcept {
        using std::swap;
        swap(mId, other.mId);
        swap(mName, other.mName);
        swap(mKind, other.mKind);
        swap(mTransform, other.mTransform);
        core::SwapSequencePointers(mGeometry, other.mGeometry);
        swap(mHasCelestialBody, other.mHasCelestialBody);
        swap(mCelestialBody, other.mCelestialBody);
    }

    ObjectId mId;
    std::string mName;
    ObjectKind mKind = ObjectKind::Generic;
    Transform mTransform;
    core::Sequence<GeometryPrimitive>* mGeometry = nullptr;
    bool mHasCelestialBody = false;
    CelestialBody mCelestialBody;
};

} // namespace lunar::world
