#pragma once

#include "world/Geometry.hpp"

namespace lunar::world {

// Достраивает meshVertices/meshIndices у GeometryPrimitive перед отправкой в snapshot.
// Используется: world WorldObject.hpp setGeometry, tests core_smoke_tests.cpp testWorldAndTerrainDataAreRenderable.
void populateGeometryPrimitiveMesh(GeometryPrimitive& primitive);

} // namespace lunar::world
