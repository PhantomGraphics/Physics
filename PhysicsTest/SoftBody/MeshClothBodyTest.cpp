#include "../pch.h"

#include "Physics/Core/SoftBody/MeshClothBody.h"
#include "Physics/Core/SoftBody/SoftBodySolver.h"

using namespace Phantom::Physics;
using Phantom::Math::Vector3df;

namespace {
// A square of n x n vertices in the plane y = height.
MeshClothParams square(int n, float size, float height) {
    MeshClothParams p;
    for (int r = 0; r < n; ++r)
        for (int c = 0; c < n; ++c)
            p.positions.push_back({ size * c / (n - 1), height, size * r / (n - 1) });
    for (int r = 0; r + 1 < n; ++r)
        for (int c = 0; c + 1 < n; ++c) {
            const int a = r * n + c;
            p.triangles.push_back({ a, a + n, a + 1 });
            p.triangles.push_back({ a + 1, a + n, a + n + 1 });
        }
    return p;
}

void run(SoftBodySolver& solver, int steps) {
    for (int i = 0; i < steps; ++i) solver.stepUnconditional();
}
}

TEST(MeshClothBodyTest, EdgesAndMassFollowTheMesh) {
    MeshClothBody body(square(3, 1.f, 1.f));
    EXPECT_EQ(body.getMesh().particles.size(), 9u);
    EXPECT_EQ(body.getMesh().edges.size(), 16u);   // 12 grid edges + 4 diagonals
    float mass = 0.f;
    for (float w : body.getMesh().particles.inverseMasses) mass += 1.f / w;
    EXPECT_NEAR(mass, 9.f, 1e-4f);
    // the middle vertex has the most area
    EXPECT_LT(body.getMesh().particles.inverseMasses[4], body.getMesh().particles.inverseMasses[0]);
}

TEST(MeshClothBodyTest, PinsHoldAndTheRestHangs) {
    auto p = square(8, 1.f, 3.f);
    p.pins = { 0, 7 };
    MeshClothBody body(p);
    SoftBodySolver solver;
    solver.addBody(&body);
    run(solver, 120);
    const auto& x = body.getMesh().particles.positions;
    EXPECT_EQ(x[0], p.positions[0]);
    EXPECT_EQ(x[7], p.positions[7]);
    EXPECT_LT(x[63].y, 2.5f);
    for (const auto& e : body.getMesh().edges)
        EXPECT_LT(glm::length(x[e.a] - x[e.b]), e.restLength * 1.1f);
}

TEST(MeshClothBodyTest, FloorCanBeDisabled) {
    MeshClothBody body(square(4, 1.f, 0.5f));
    SoftBodySolver solver;
    solver.params().floorEnabled = false;
    solver.addBody(&body);
    run(solver, 120);
    EXPECT_LT(body.getMesh().particles.positions[5].y, -1.f);
}

TEST(MeshClothBodyTest, AirPushesAlongTheNormalOnly) {
    MeshClothBody body(square(4, 1.f, 3.f));       // horizontal: normals are +-Y
    SoftBodySolver solver;
    solver.solverParams().gravity = {};
    solver.solverParams().airDrag = 5.f;
    solver.solverParams().airVelocity = { 4.f, 2.f, 0.f };
    solver.addBody(&body);
    run(solver, 60);
    const auto& v = body.getMesh().particles.velocities[5];
    EXPECT_GT(v.y, 0.5f);
    EXPECT_LT(std::abs(v.x), v.y * 0.1f);   // the sheet bends a little, so not exactly zero
}

TEST(MeshClothBodyTest, SelfCollisionKeepsLayersApart) {
    // two separate sheets, one above the other, in one body
    auto low = square(5, 1.f, 0.2f);
    const auto high = square(5, 1.f, 0.5f);
    const int offset = static_cast<int>(low.positions.size());
    low.positions.insert(low.positions.end(), high.positions.begin(), high.positions.end());
    for (const auto& f : high.triangles)
        low.triangles.push_back({ f.a + offset, f.b + offset, f.c + offset });
    for (const bool self : { false, true }) {
        MeshClothBody body(low);
        SoftBodySolver solver;
        solver.solverParams().selfCollisionEnabled = self;
        solver.solverParams().selfCollisionThickness = solver.solverParams().selfCollisionCellSize = 0.1f;
        solver.addBody(&body);
        run(solver, 120);
        const float gap = body.getMesh().particles.positions[offset + 12].y - body.getMesh().particles.positions[12].y;
        if (self) EXPECT_GT(gap, 0.08f);
        else EXPECT_LT(gap, 0.02f);
    }
}
