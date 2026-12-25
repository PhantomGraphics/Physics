#pragma once

#include <cmath>
#include "Physics/Core/SoftBody/TetMeshSoftBody.h"

namespace TestMeshes {

using Phantom::Math::Vector3df;
using Phantom::Physics::TetMeshSoftBodyParams;

// Welded UV sphere with outward (counter-clockwise from outside) triangles.
inline TetMeshSoftBodyParams uvSphere(const Vector3df& center, float radius, int segments = 16, int rings = 10) {
    TetMeshSoftBodyParams p;
    const float pi = 3.14159265358979f;
    p.positions.push_back(center + Vector3df(0.f, radius, 0.f));                         // 0: top
    for (int r = 1; r < rings; ++r) {
        const float phi = pi * r / rings;
        for (int s = 0; s < segments; ++s) {
            const float theta = 2.f * pi * s / segments;
            p.positions.push_back(center + radius * Vector3df(std::sin(phi) * std::cos(theta), std::cos(phi), std::sin(phi) * std::sin(theta)));
        }
    }
    p.positions.push_back(center - Vector3df(0.f, radius, 0.f));                         // last: bottom
    const int bottom = static_cast<int>(p.positions.size()) - 1;
    auto ring = [&](int r, int s) { return 1 + (r - 1) * segments + (s % segments); };
    for (int s = 0; s < segments; ++s) p.triangles.push_back({ 0, ring(1, s + 1), ring(1, s) });
    for (int r = 1; r + 1 < rings; ++r)
        for (int s = 0; s < segments; ++s) {
            p.triangles.push_back({ ring(r, s), ring(r, s + 1), ring(r + 1, s) });
            p.triangles.push_back({ ring(r, s + 1), ring(r + 1, s + 1), ring(r + 1, s) });
        }
    for (int s = 0; s < segments; ++s) p.triangles.push_back({ bottom, ring(rings - 1, s), ring(rings - 1, s + 1) });

    // make the orientation outward whatever the winding above produced
    double v = 0.0;
    for (const auto& t : p.triangles)
        v += glm::dot(p.positions[t.a], glm::cross(p.positions[t.b], p.positions[t.c]));
    if (v < 0.0)
        for (auto& t : p.triangles) std::swap(t.b, t.c);
    return p;
}


// Axis-aligned box with outward triangles.
inline TetMeshSoftBodyParams box(const Vector3df& center, const Vector3df& half) {
    TetMeshSoftBodyParams p;
    for (int i = 0; i < 8; ++i)
        p.positions.push_back(center + Vector3df((i & 1) ? half.x : -half.x, (i & 2) ? half.y : -half.y, (i & 4) ? half.z : -half.z));
    const int quads[6][4] = { {0,1,3,2}, {4,6,7,5}, {0,4,5,1}, {2,3,7,6}, {0,2,6,4}, {1,5,7,3} };
    for (const auto& q : quads) {
        p.triangles.push_back({ q[0], q[1], q[2] });
        p.triangles.push_back({ q[0], q[2], q[3] });
    }
    double v = 0.0;
    for (const auto& t : p.triangles)
        v += glm::dot(p.positions[t.a], glm::cross(p.positions[t.b], p.positions[t.c]));
    if (v < 0.0)
        for (auto& t : p.triangles) std::swap(t.b, t.c);
    return p;
}

} // namespace TestMeshes
