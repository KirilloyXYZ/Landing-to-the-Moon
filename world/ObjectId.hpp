#pragma once

namespace lunar::world {

// Стабильный идентификатор объекта внутри World. Ноль считается невалидным,
// чтобы ошибки “не нашли объект” были явными.
// Используется: world World.hpp createObject, simulation RealtimeSimulation.cpp initializeWorldObjects.
struct ObjectId {
    unsigned long long value = 0;

    static ObjectId invalid() {
        return ObjectId{};
    }

    bool isValid() const {
        return value != 0;
    }
};

inline bool operator==(ObjectId left, ObjectId right) {
    return left.value == right.value;
}

inline bool operator!=(ObjectId left, ObjectId right) {
    return !(left == right);
}

} // namespace lunar::world
