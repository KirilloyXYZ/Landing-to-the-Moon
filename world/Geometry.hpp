#pragma once

#include "core/sequence/SequenceHelpers.hpp"
#include "world/Transform.hpp"

#include <array>
#include <cmath>
#include <string>
#include <utility>

namespace lunar::world {

// Минимальный набор примитивов, из которых C++ строит сетку для визуала.
// Используется: vehicle LanderGeometryPrimitives.cpp primitive, world GeometryMesh.cpp populateGeometryPrimitiveMesh.
enum class GeometryPrimitiveType {
    Box,
    Cylinder,
    Frustum,
    Cone,
    Sphere
};

// Описание одного визуального примитива и его уже сгенерированной сетки.
// Используется: world WorldObject.hpp setGeometry, vehicle LanderGeometryPrimitives.cpp landerGeometryPrimitives, visual scene.py update.
struct GeometryPrimitive {
    std::string name;
    GeometryPrimitiveType type = GeometryPrimitiveType::Box;
    std::string material = "default";
    Transform transform = Transform::identity();

    // Размеры зависят от типа примитива:
    // Параллелепипед: x, y, z
    // Цилиндр: радиус, высота
    // Усеченный конус: нижний радиус, верхний радиус, высота
    // Конус: радиус, высота
    // Сфера: радиус
    std::array<double, 4> dimensions{};
    int segments = 24;

    // Готовая локальная сетка для визуала: C++ строит ее из простого описания выше.
    // В каждой вершине лежит position xyz, затем normal xyz.
    core::Sequence<std::array<double, 6>>* meshVertices =
        core::MakeSequence<std::array<double, 6>>();
    core::Sequence<unsigned int>* meshIndices =
        core::MakeSequence<unsigned int>();

    GeometryPrimitive() = default;

    ~GeometryPrimitive() {
        core::DeleteSequence(meshVertices);
        core::DeleteSequence(meshIndices);
    }

    GeometryPrimitive(const GeometryPrimitive& other)
        : name(other.name),
          type(other.type),
          material(other.material),
          transform(other.transform),
          dimensions(other.dimensions),
          segments(other.segments),
          meshVertices(core::CloneSequenceOrEmpty(other.meshVertices)),
          meshIndices(core::CloneSequenceOrEmpty(other.meshIndices)) {}

    GeometryPrimitive& operator=(const GeometryPrimitive& other) {
        if (this != &other) {
            GeometryPrimitive copy(other);
            swap(copy);
        }
        return *this;
    }

    GeometryPrimitive(GeometryPrimitive&& other) noexcept
        : name(std::move(other.name)),
          type(other.type),
          material(std::move(other.material)),
          transform(other.transform),
          dimensions(other.dimensions),
          segments(other.segments),
          meshVertices(other.meshVertices),
          meshIndices(other.meshIndices) {
        other.meshVertices = nullptr;
        other.meshIndices = nullptr;
    }

    GeometryPrimitive& operator=(GeometryPrimitive&& other) noexcept {
        if (this != &other) {
            GeometryPrimitive moved(std::move(other));
            swap(moved);
        }
        return *this;
    }

    void swap(GeometryPrimitive& other) noexcept {
        using std::swap;
        swap(name, other.name);
        swap(type, other.type);
        swap(material, other.material);
        swap(transform, other.transform);
        swap(dimensions, other.dimensions);
        swap(segments, other.segments);
        core::SwapSequencePointers(meshVertices, other.meshVertices);
        core::SwapSequencePointers(meshIndices, other.meshIndices);
    }

    bool hasRenderMesh() const {
        return meshVertices != nullptr &&
               meshIndices != nullptr &&
               !meshVertices->IsEmpty() &&
               !meshIndices->IsEmpty() &&
               meshIndices->GetLength() % 3 == 0;
    }

    bool isFinite() const {
        if (!transform.isFinite() || segments < 0) {
            return false;
        }
        for (double dimension : dimensions) {
            if (!std::isfinite(dimension) || dimension < 0.0) {
                return false;
            }
        }
        if (meshVertices == nullptr || meshIndices == nullptr) {
            return false;
        }
        for (int i = 0; i < meshVertices->GetLength(); ++i) {
            const auto& vertex = meshVertices->Get(i);
            for (double value : vertex) {
                if (!std::isfinite(value)) {
                    return false;
                }
            }
        }
        if (!meshIndices->IsEmpty() && meshIndices->GetLength() % 3 != 0) {
            return false;
        }
        for (int i = 0; i < meshIndices->GetLength(); ++i) {
            if (meshIndices->Get(i) >=
                static_cast<unsigned int>(meshVertices->GetLength())) {
                return false;
            }
        }
        return true;
    }
};

} // namespace lunar::world
