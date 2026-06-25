#pragma once

#include "world/WorldObject.hpp"

#include <string>
#include <utility>

namespace lunar::world {

// Снимок всего мира на момент времени: именно его получает VisualTelemetry.
// Используется: simulation RealtimeSimulation.cpp telemetry, visual simulation.py _interpolate_world_snapshot.
struct WorldSnapshot {
    double timeSec = 0.0;
    core::Sequence<ObjectSnapshot>* objects =
        core::MakeSequence<ObjectSnapshot>();

    WorldSnapshot() = default;

    ~WorldSnapshot() {
        core::DeleteSequence(objects);
    }

    WorldSnapshot(const WorldSnapshot& other)
        : timeSec(other.timeSec),
          objects(core::CloneSequenceOrEmpty(other.objects)) {}

    WorldSnapshot& operator=(const WorldSnapshot& other) {
        if (this != &other) {
            WorldSnapshot copy(other);
            swap(copy);
        }
        return *this;
    }

    WorldSnapshot(WorldSnapshot&& other) noexcept
        : timeSec(other.timeSec),
          objects(other.objects) {
        other.objects = nullptr;
    }

    WorldSnapshot& operator=(WorldSnapshot&& other) noexcept {
        if (this != &other) {
            core::DeleteSequence(objects);
            timeSec = other.timeSec;
            objects = other.objects;
            other.objects = nullptr;
        }
        return *this;
    }

    void swap(WorldSnapshot& other) noexcept {
        using std::swap;
        swap(timeSec, other.timeSec);
        core::SwapSequencePointers(objects, other.objects);
    }
};

// Простейший контейнер объектов сцены: Луна, Земля, Солнце, lander и marker.
// Используется: simulation RealtimeSimulation.cpp initializeWorldObjects, simulation RealtimeSimulation.cpp updateWorldObjects.
class World {
public:
    World()
        : mObjects(core::MakeSequence<WorldObject>()) {}

    ~World() {
        core::DeleteSequence(mObjects);
    }

    World(const World& other)
        : mNextObjectId(other.mNextObjectId),
          mObjects(core::CloneSequenceOrEmpty(other.mObjects)) {}

    World& operator=(const World& other) {
        if (this != &other) {
            World copy(other);
            swap(copy);
        }
        return *this;
    }

    World(World&& other) noexcept
        : mNextObjectId(other.mNextObjectId),
          mObjects(other.mObjects) {
        other.mObjects = nullptr;
    }

    World& operator=(World&& other) noexcept {
        if (this != &other) {
            core::DeleteSequence(mObjects);
            mNextObjectId = other.mNextObjectId;
            mObjects = other.mObjects;
            other.mObjects = nullptr;
        }
        return *this;
    }

    // Создает объект и выдает ссылку на него для дальнейшей настройки.
    // Используется: simulation RealtimeSimulation.cpp initializeWorldObjects.
    WorldObject& createObject(
        std::string name,
        ObjectKind kind = ObjectKind::Generic,
        Transform transform = Transform::identity()) {
        const ObjectId id = allocateObjectId();
        const WorldObject object(id, name, kind, transform);
        mObjects->Append(object);
        return mObjects->GetMutable(mObjects->GetLength() - 1);
    }

    WorldObject* find(ObjectId id) {
        for (int i = 0; i < mObjects->GetLength(); ++i) {
            if (mObjects->Get(i).id() == id) {
                return &mObjects->GetMutable(i);
            }
        }
        return nullptr;
    }

    const WorldObject* find(ObjectId id) const {
        for (int i = 0; i < mObjects->GetLength(); ++i) {
            if (mObjects->Get(i).id() == id) {
                return &mObjects->Get(i);
            }
        }
        return nullptr;
    }

    // Собирает read-only снимок всех объектов для telemetry.
    // Используется: simulation RealtimeSimulation.cpp telemetry.
    WorldSnapshot snapshot(double timeSec) const {
        WorldSnapshot result;
        result.timeSec = timeSec;
        for (int i = 0; i < mObjects->GetLength(); ++i) {
            result.objects->Append(mObjects->Get(i).snapshot());
        }
        return result;
    }

private:
    ObjectId allocateObjectId() {
        return ObjectId{mNextObjectId++};
    }

    void swap(World& other) noexcept {
        using std::swap;
        swap(mNextObjectId, other.mNextObjectId);
        core::SwapSequencePointers(mObjects, other.mObjects);
    }

    unsigned long long mNextObjectId = 1;
    core::Sequence<WorldObject>* mObjects = nullptr;
};

} // namespace lunar::world
