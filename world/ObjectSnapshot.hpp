#pragma once

#include "core/sequence/SequenceHelpers.hpp"
#include "world/CelestialBody.hpp"
#include "world/ObjectId.hpp"
#include "world/Geometry.hpp"
#include "world/Transform.hpp"

#include <string>
#include <utility>

namespace lunar::world {

// Тип объекта в world snapshot: визуал по нему понимает, как рисовать сущность.
// Используется: world WorldObject.hpp snapshot, visual celestial.py sky_bodies_from_telemetry, visual scene.py update.
enum class ObjectKind {
    Generic,
    CelestialBody,
    Rocket,
    VisualMarker
};

// Снимок WorldObject только на чтение для pybind/Python: без указателей и владения.
// Используется: world World.hpp snapshot, simulation VisualTelemetry.hpp VisualTelemetry, visual simulation.py _interpolate_world_snapshot.
struct ObjectSnapshot {
    ObjectId id;
    ObjectKind kind = ObjectKind::Generic;
    std::string name;
    Transform transform;
    bool active = true;
    core::Sequence<GeometryPrimitive>* geometry =
        core::MakeSequence<GeometryPrimitive>();
    bool hasCelestialBody = false;
    CelestialBody celestialBody;

    ObjectSnapshot() = default;

    ~ObjectSnapshot() {
        core::DeleteSequence(geometry);
    }

    ObjectSnapshot(const ObjectSnapshot& other)
        : id(other.id),
          kind(other.kind),
          name(other.name),
          transform(other.transform),
          active(other.active),
          geometry(core::CloneSequenceOrEmpty(other.geometry)),
          hasCelestialBody(other.hasCelestialBody),
          celestialBody(other.celestialBody) {}

    ObjectSnapshot& operator=(const ObjectSnapshot& other) {
        if (this != &other) {
            ObjectSnapshot copy(other);
            swap(copy);
        }
        return *this;
    }

    ObjectSnapshot(ObjectSnapshot&& other) noexcept
        : id(other.id),
          kind(other.kind),
          name(std::move(other.name)),
          transform(other.transform),
          active(other.active),
          geometry(other.geometry),
          hasCelestialBody(other.hasCelestialBody),
          celestialBody(other.celestialBody) {
        other.geometry = nullptr;
    }

    ObjectSnapshot& operator=(ObjectSnapshot&& other) noexcept {
        if (this != &other) {
            ObjectSnapshot moved(std::move(other));
            swap(moved);
        }
        return *this;
    }

    void swap(ObjectSnapshot& other) noexcept {
        using std::swap;
        swap(id, other.id);
        swap(kind, other.kind);
        swap(name, other.name);
        swap(transform, other.transform);
        swap(active, other.active);
        core::SwapSequencePointers(geometry, other.geometry);
        swap(hasCelestialBody, other.hasCelestialBody);
        swap(celestialBody, other.celestialBody);
    }
};

} // namespace lunar::world
