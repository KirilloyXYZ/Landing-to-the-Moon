#include "math/MathUtils.hpp"
#include "math/Quaternion.hpp"
#include "math/Vector3.hpp"
#include "tests/TestUtils.hpp"

#include <cmath>
#include <iostream>

namespace {

using lunar::math::Quaternion;
using lunar::math::Vector3;
using lunar::tests::requireClose;
using lunar::tests::requireVectorClose;

void testVectorCrossProduct() {
    const Vector3 result = lunar::math::cross(Vector3::unitX(), Vector3::unitY());
    requireVectorClose(result, Vector3::unitZ(), 1.0e-12, "cross(X,Y)");
}

void testVectorDotAndLength() {
    const Vector3 value{3.0, 4.0, 12.0};
    requireClose(lunar::math::dot(Vector3::unitX(), Vector3::unitY()), 0.0, 1.0e-12, "dot orthogonal");
    requireClose(lunar::math::dot(value, value), 169.0, 1.0e-12, "dot self");
    requireClose(value.norm(), 13.0, 1.0e-12, "vector length");
}

void testQuaternionIdentityNormalizeAndRotation() {
    const Vector3 value{1.0, 2.0, 3.0};
    requireVectorClose(Quaternion::identity().rotateBodyToWorld(value), value, 1.0e-12, "identity rotation");

    const Quaternion q{2.0, 0.0, 0.0, 0.0};
    requireClose(q.normalized().norm(), 1.0, 1.0e-12, "quaternion normalized length");

    const Quaternion quarterTurn =
        Quaternion::fromAxisAngle(Vector3::unitY(), lunar::math::degToRad(90.0));
    requireVectorClose(
        quarterTurn.rotateBodyToWorld(Vector3::unitX()),
        Vector3{0.0, 0.0, -1.0},
        1.0e-12,
        "quaternion Y rotation");
}

void testPitchCreatesExpectedTilt() {
    const Quaternion q = Quaternion::fromAxisAngle(Vector3::unitZ(), lunar::math::degToRad(3.0));
    const Vector3 bodyUpWorld = q.rotateBodyToWorld(Vector3::unitY());
    const double tilt =
        std::acos(lunar::math::clampUnit(lunar::math::dot(bodyUpWorld, Vector3::unitY())));

    requireClose(tilt, lunar::math::degToRad(3.0), 1.0e-12, "pitch tilt");
}

} // namespace

int main() {
    testVectorCrossProduct();
    testVectorDotAndLength();
    testQuaternionIdentityNormalizeAndRotation();
    testPitchCreatesExpectedTilt();

    std::cout << "Math tests passed.\n";
    return 0;
}
