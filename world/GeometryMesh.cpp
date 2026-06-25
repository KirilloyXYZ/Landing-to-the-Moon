#include "world/GeometryMesh.hpp"

#include "math/Vector3.hpp"

#include <array>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace lunar::world {
namespace {

const double pi = 3.141592653589793238462643383279502884;
const unsigned int kMaxMeshIndex = static_cast<unsigned int>(-1);

math::Vector3 normalizedOrFallback(const math::Vector3& value, const math::Vector3& fallback) {
    return value.norm() > 1.0e-12 ? value.normalized() : fallback.normalized();
}

unsigned int pushVertex(
    core::Sequence<std::array<double, 6>>* vertices,
    const math::Vector3& position,
    const math::Vector3& normal) {

    // Вершина хранит сразу position и normal, потому что pybind потом передает
    // один простой массив в visual renderer без дополнительных C++ объектов.
    // Используется: world GeometryMesh.cpp makeBox, world GeometryMesh.cpp makeCylinder.
    if (static_cast<unsigned long long>(vertices->GetLength()) >=
        static_cast<unsigned long long>(kMaxMeshIndex)) {
        throw std::runtime_error("Geometry render mesh has too many vertices.");
    }

    const unsigned int index = static_cast<unsigned int>(vertices->GetLength());
    vertices->Append({
        position.x,
        position.y,
        position.z,
        normal.x,
        normal.y,
        normal.z
    });
    return index;
}

void pushTriangle(
    core::Sequence<unsigned int>* indices,
    unsigned int a,
    unsigned int b,
    unsigned int c) {

    indices->Append(a);
    indices->Append(b);
    indices->Append(c);
}

int circularSegments(int requestedSegments) {
    return std::max(8, requestedSegments > 0 ? requestedSegments : 24);
}

void makeBox(GeometryPrimitive& primitive) {
    // Параллелепипед делается с отдельными вершинами на каждую грань, чтобы нормали были
    // жесткими по ребрам, а не сглаживали куб как шар.
    // Используется: world GeometryMesh.cpp populateGeometryPrimitiveMesh.
    const double x = primitive.dimensions[0] * 0.5;
    const double y = primitive.dimensions[1] * 0.5;
    const double z = primitive.dimensions[2] * 0.5;

    const std::array<std::array<math::Vector3, 4>, 6> faces{{
        {{{-x, -y,  z}, { x, -y,  z}, { x,  y,  z}, {-x,  y,  z}}},
        {{{ x, -y, -z}, {-x, -y, -z}, {-x,  y, -z}, { x,  y, -z}}},
        {{{-x,  y,  z}, { x,  y,  z}, { x,  y, -z}, {-x,  y, -z}}},
        {{{-x, -y, -z}, { x, -y, -z}, { x, -y,  z}, {-x, -y,  z}}},
        {{{ x, -y,  z}, { x, -y, -z}, { x,  y, -z}, { x,  y,  z}}},
        {{{-x, -y, -z}, {-x, -y,  z}, {-x,  y,  z}, {-x,  y, -z}}},
    }};
    const std::array<math::Vector3, 6> normals{{
        {0.0, 0.0, 1.0},
        {0.0, 0.0, -1.0},
        {0.0, 1.0, 0.0},
        {0.0, -1.0, 0.0},
        {1.0, 0.0, 0.0},
        {-1.0, 0.0, 0.0},
    }};

    for (std::size_t face = 0; face < faces.size(); ++face) {
        const unsigned int start =
            static_cast<unsigned int>(primitive.meshVertices->GetLength());
        for (const math::Vector3& position : faces[face]) {
            pushVertex(primitive.meshVertices, position, normals[face]);
        }
        pushTriangle(primitive.meshIndices, start, start + 1, start + 2);
        pushTriangle(primitive.meshIndices, start, start + 2, start + 3);
    }
}

void makeCylinder(GeometryPrimitive& primitive) {
    // Цилиндр строится из боковой ленты и отдельных крышек: у боковой поверхности
    // радиальные нормали, у крышек нормали строго вверх/вниз.
    // Используется: world GeometryMesh.cpp populateGeometryPrimitiveMesh.
    const double radius = primitive.dimensions[0];
    const double height = primitive.dimensions[1];
    const double half = height * 0.5;
    const int segments = circularSegments(primitive.segments);

    for (int i = 0; i < segments; ++i) {
        const double angle = 2.0 * pi * static_cast<double>(i) / static_cast<double>(segments);
        const double x = std::cos(angle) * radius;
        const double z = std::sin(angle) * radius;
        const math::Vector3 normal{std::cos(angle), 0.0, std::sin(angle)};
        pushVertex(primitive.meshVertices, {x, -half, z}, normal);
        pushVertex(primitive.meshVertices, {x, half, z}, normal);
    }

    for (int i = 0; i < segments; ++i) {
        const int j = (i + 1) % segments;
        pushTriangle(
            primitive.meshIndices,
            static_cast<unsigned int>(2 * i),
            static_cast<unsigned int>(2 * j + 1),
            static_cast<unsigned int>(2 * j));
        pushTriangle(
            primitive.meshIndices,
            static_cast<unsigned int>(2 * i),
            static_cast<unsigned int>(2 * i + 1),
            static_cast<unsigned int>(2 * j + 1));
    }

    const unsigned int topCenter = pushVertex(primitive.meshVertices, {0.0, half, 0.0}, {0.0, 1.0, 0.0});
    const unsigned int bottomCenter = pushVertex(primitive.meshVertices, {0.0, -half, 0.0}, {0.0, -1.0, 0.0});

    for (int i = 0; i < segments; ++i) {
        const int j = (i + 1) % segments;
        const double ai = 2.0 * pi * static_cast<double>(i) / static_cast<double>(segments);
        const double aj = 2.0 * pi * static_cast<double>(j) / static_cast<double>(segments);

        const unsigned int topI = pushVertex(
            primitive.meshVertices,
            {std::cos(ai) * radius, half, std::sin(ai) * radius},
            {0.0, 1.0, 0.0});
        const unsigned int topJ = pushVertex(
            primitive.meshVertices,
            {std::cos(aj) * radius, half, std::sin(aj) * radius},
            {0.0, 1.0, 0.0});
        pushTriangle(primitive.meshIndices, topCenter, topJ, topI);

        const unsigned int bottomJ = pushVertex(
            primitive.meshVertices,
            {std::cos(aj) * radius, -half, std::sin(aj) * radius},
            {0.0, -1.0, 0.0});
        const unsigned int bottomI = pushVertex(
            primitive.meshVertices,
            {std::cos(ai) * radius, -half, std::sin(ai) * radius},
            {0.0, -1.0, 0.0});
        pushTriangle(primitive.meshIndices, bottomCenter, bottomI, bottomJ);
    }
}

void makeFrustum(GeometryPrimitive& primitive) {
    // Усеченный конус нужен для корпуса и сопел lander-а. Нормаль боковой стенки
    // учитывает разницу радиусов, чтобы свет правильно ложился на наклонную поверхность.
    // Используется: world GeometryMesh.cpp populateGeometryPrimitiveMesh.
    const double bottomRadius = primitive.dimensions[0];
    const double topRadius = primitive.dimensions[1];
    const double height = primitive.dimensions[2];
    const double half = height * 0.5;
    const double normalY = (bottomRadius - topRadius) / std::max(height, 1.0e-6);
    const int segments = circularSegments(primitive.segments);

    for (int i = 0; i < segments; ++i) {
        const double angle = 2.0 * pi * static_cast<double>(i) / static_cast<double>(segments);
        const double xDir = std::cos(angle);
        const double zDir = std::sin(angle);
        const math::Vector3 normal = normalizedOrFallback({xDir, normalY, zDir}, {xDir, 0.0, zDir});
        pushVertex(primitive.meshVertices, {xDir * bottomRadius, -half, zDir * bottomRadius}, normal);
        pushVertex(primitive.meshVertices, {xDir * topRadius, half, zDir * topRadius}, normal);
    }

    for (int i = 0; i < segments; ++i) {
        const int j = (i + 1) % segments;
        pushTriangle(
            primitive.meshIndices,
            static_cast<unsigned int>(2 * i),
            static_cast<unsigned int>(2 * j + 1),
            static_cast<unsigned int>(2 * j));
        pushTriangle(
            primitive.meshIndices,
            static_cast<unsigned int>(2 * i),
            static_cast<unsigned int>(2 * i + 1),
            static_cast<unsigned int>(2 * j + 1));
    }

    const unsigned int topCenter = pushVertex(primitive.meshVertices, {0.0, half, 0.0}, {0.0, 1.0, 0.0});
    const unsigned int bottomCenter = pushVertex(primitive.meshVertices, {0.0, -half, 0.0}, {0.0, -1.0, 0.0});

    for (int i = 0; i < segments; ++i) {
        const int j = (i + 1) % segments;
        const double ai = 2.0 * pi * static_cast<double>(i) / static_cast<double>(segments);
        const double aj = 2.0 * pi * static_cast<double>(j) / static_cast<double>(segments);

        const unsigned int topI = pushVertex(
            primitive.meshVertices,
            {std::cos(ai) * topRadius, half, std::sin(ai) * topRadius},
            {0.0, 1.0, 0.0});
        const unsigned int topJ = pushVertex(
            primitive.meshVertices,
            {std::cos(aj) * topRadius, half, std::sin(aj) * topRadius},
            {0.0, 1.0, 0.0});
        pushTriangle(primitive.meshIndices, topCenter, topJ, topI);

        const unsigned int bottomJ = pushVertex(
            primitive.meshVertices,
            {std::cos(aj) * bottomRadius, -half, std::sin(aj) * bottomRadius},
            {0.0, -1.0, 0.0});
        const unsigned int bottomI = pushVertex(
            primitive.meshVertices,
            {std::cos(ai) * bottomRadius, -half, std::sin(ai) * bottomRadius},
            {0.0, -1.0, 0.0});
        pushTriangle(primitive.meshIndices, bottomCenter, bottomI, bottomJ);
    }
}

void makeCone(GeometryPrimitive& primitive) {
    const double radius = primitive.dimensions[0];
    const double height = primitive.dimensions[1];
    const int segments = circularSegments(primitive.segments);
    const math::Vector3 tip{0.0, -height, 0.0};

    for (int i = 0; i < segments; ++i) {
        const int j = (i + 1) % segments;
        const double ai = 2.0 * pi * static_cast<double>(i) / static_cast<double>(segments);
        const double aj = 2.0 * pi * static_cast<double>(j) / static_cast<double>(segments);
        const math::Vector3 p0{std::cos(ai) * radius, 0.0, std::sin(ai) * radius};
        const math::Vector3 p1{std::cos(aj) * radius, 0.0, std::sin(aj) * radius};
        const math::Vector3 normal = normalizedOrFallback(
            {std::cos(ai) + std::cos(aj), radius / std::max(height, 1.0e-6), std::sin(ai) + std::sin(aj)},
            {0.0, 1.0, 0.0});

        const unsigned int start =
            static_cast<unsigned int>(primitive.meshVertices->GetLength());
        pushVertex(primitive.meshVertices, p0, normal);
        pushVertex(primitive.meshVertices, p1, normal);
        pushVertex(primitive.meshVertices, tip, normal);
        pushTriangle(primitive.meshIndices, start, start + 1, start + 2);
    }

    const unsigned int center = pushVertex(primitive.meshVertices, {0.0, 0.0, 0.0}, {0.0, 1.0, 0.0});
    for (int i = 0; i < segments; ++i) {
        const int j = (i + 1) % segments;
        const double ai = 2.0 * pi * static_cast<double>(i) / static_cast<double>(segments);
        const double aj = 2.0 * pi * static_cast<double>(j) / static_cast<double>(segments);
        const unsigned int pJ = pushVertex(
            primitive.meshVertices,
            {std::cos(aj) * radius, 0.0, std::sin(aj) * radius},
            {0.0, 1.0, 0.0});
        const unsigned int pI = pushVertex(
            primitive.meshVertices,
            {std::cos(ai) * radius, 0.0, std::sin(ai) * radius},
            {0.0, 1.0, 0.0});
        pushTriangle(primitive.meshIndices, center, pJ, pI);
    }
}

void makeSphere(GeometryPrimitive& primitive) {
    // Сфера нужна для шарниров/небольших деталей; нормаль равна направлению от центра.
    // Используется: world GeometryMesh.cpp populateGeometryPrimitiveMesh.
    const double radius = primitive.dimensions[0];
    const int segments = circularSegments(primitive.segments);
    const int rings = std::max(4, segments / 2);

    for (int ring = 0; ring <= rings; ++ring) {
        const double theta = pi * static_cast<double>(ring) / static_cast<double>(rings);
        const double y = std::cos(theta);
        const double sinTheta = std::sin(theta);
        for (int segment = 0; segment < segments; ++segment) {
            const double phi = 2.0 * pi * static_cast<double>(segment) / static_cast<double>(segments);
            const double x = std::cos(phi) * sinTheta;
            const double z = std::sin(phi) * sinTheta;
            const math::Vector3 normal = normalizedOrFallback({x, y, z}, {0.0, 1.0, 0.0});
            pushVertex(primitive.meshVertices, normal * radius, normal);
        }
    }

    for (int ring = 0; ring < rings; ++ring) {
        for (int segment = 0; segment < segments; ++segment) {
            const unsigned int a = static_cast<unsigned int>(ring * segments + segment);
            const unsigned int b = static_cast<unsigned int>(ring * segments + ((segment + 1) % segments));
            const unsigned int c = static_cast<unsigned int>((ring + 1) * segments + segment);
            const unsigned int d = static_cast<unsigned int>((ring + 1) * segments + ((segment + 1) % segments));
            pushTriangle(primitive.meshIndices, a, b, c);
            pushTriangle(primitive.meshIndices, b, d, c);
        }
    }
}

} // namespace

void populateGeometryPrimitiveMesh(GeometryPrimitive& primitive) {
    // Это единственная точка генерации сетки для геометрии мира:
    // WorldObject хранит примитивы уже с готовыми вершинами для Python.
    // Используется: world WorldObject.hpp setGeometry.
    primitive.meshVertices->Clear();
    primitive.meshIndices->Clear();

    switch (primitive.type) {
    case GeometryPrimitiveType::Box:
        makeBox(primitive);
        break;
    case GeometryPrimitiveType::Cylinder:
        makeCylinder(primitive);
        break;
    case GeometryPrimitiveType::Frustum:
        makeFrustum(primitive);
        break;
    case GeometryPrimitiveType::Cone:
        makeCone(primitive);
        break;
    case GeometryPrimitiveType::Sphere:
        makeSphere(primitive);
        break;
    }
}

} // namespace lunar::world
