#include "pch.h"

#include <cmath>
#include "Physics/Core/PressureConstraint.h"
#include "Physics/Core/SoftBodySolver.h"
#include "Physics/Core/TetMeshSoftBody.h"

using namespace Phantom::Physics;
using Phantom::Math::Vector3df;

namespace {

// Welded UV sphere with outward (counter-clockwise from outside) triangles.
TetMeshSoftBodyParams uvSphere(const Vector3df& center, float radius, int segments = 16, int rings = 10) {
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

float sphereVolume(float r) { return 4.f / 3.f * 3.14159265f * r * r * r; }

void run(SoftBodySolver& solver, int steps) {
    for (int i = 0; i < steps; ++i) solver.stepUnconditional();
}

} // namespace

TEST(TetMeshSoftBodyTest, SphereMakesAClosedValidTetMesh) {
    TetMeshSoftBody body(uvSphere({ 0.f, 1.f, 0.f }, 0.5f));
    EXPECT_TRUE(body.isValid());
    EXPECT_TRUE(body.isClosed());
    EXPECT_GT(body.getMesh().tetrahedra.size(), 100u);
    EXPECT_FALSE(body.getMesh().faces.empty());
    for (const auto& t : body.getMesh().tetrahedra) EXPECT_GT(t.restVolume, 0.f);
}

TEST(TetMeshSoftBodyTest, RestVolumeIsNearTheSphereVolume) {
    TetMeshSoftBody body(uvSphere({ 0.f, 1.f, 0.f }, 0.5f));
    ASSERT_TRUE(body.isValid());
    // The voxelisation also fills the cells the surface touches, so it may exceed the sphere.
    EXPECT_GT(body.getRestVolume(), 0.7f * sphereVolume(0.5f));
    EXPECT_LT(body.getRestVolume(), 1.6f * sphereVolume(0.5f));
    EXPECT_NEAR(body.getTotalVolume(), body.getRestVolume(), 1e-4f);
}

TEST(TetMeshSoftBodyTest, BoundaryFacesPointOutwardAndEncloseTheVolume) {
    TetMeshSoftBody body(uvSphere({ 0.f, 1.f, 0.f }, 0.5f));
    ASSERT_TRUE(body.isValid());
    EXPECT_GT(body.getSurfaceVolume(), 0.f);
    EXPECT_NEAR(body.getSurfaceVolume(), body.getTotalVolume(), 1e-3f * body.getTotalVolume());
}

TEST(TetMeshSoftBodyTest, SurfaceVerticesAreEmbeddedAtTheirRestPositions) {
    const auto params = uvSphere({ 0.3f, 1.f, -0.2f }, 0.5f);
    TetMeshSoftBody body(params);
    ASSERT_TRUE(body.isValid());
    std::vector<Vector3df> surface;
    body.getSurfacePositions(surface);
    ASSERT_EQ(surface.size(), params.positions.size());
    for (size_t i = 0; i < surface.size(); ++i)
        EXPECT_LT(glm::length(surface[i] - params.positions[i]), 1e-4f) << "vertex " << i;
}

TEST(TetMeshSoftBodyTest, SurfaceFollowsTheNodes) {
    TetMeshSoftBody body(uvSphere({ 0.f, 1.f, 0.f }, 0.5f));
    ASSERT_TRUE(body.isValid());
    for (auto& pos : body.getMesh().particles.positions) pos += Vector3df(0.f, 2.f, 0.f);
    std::vector<Vector3df> surface;
    body.getSurfacePositions(surface);
    EXPECT_NEAR(surface[0].y, 1.5f + 2.f, 1e-4f);   // the top vertex moved with the nodes
}

TEST(TetMeshSoftBodyTest, MassIsNormalisedToAnAverageOfOne) {
    TetMeshSoftBody body(uvSphere({ 0.f, 1.f, 0.f }, 0.5f));
    ASSERT_TRUE(body.isValid());
    double mass = 0.0;
    for (float w : body.getMesh().particles.inverseMasses) mass += 1.0 / w;
    EXPECT_NEAR(mass / body.getMesh().particles.size(), 1.0, 1e-3);
}

TEST(TetMeshSoftBodyTest, InvalidInputGivesAnInvalidBody) {
    TetMeshSoftBodyParams empty;
    EXPECT_FALSE(TetMeshSoftBody(empty).isValid());

    auto bad = uvSphere({ 0.f, 1.f, 0.f }, 0.5f);
    bad.triangles[0].a = 100000;
    TetMeshSoftBody body(bad);
    EXPECT_FALSE(body.isValid());
    XPBDSolver solver;
    body.build(solver);                         // does nothing
    EXPECT_EQ(solver.getConstraintCount(), 0u);
    std::vector<Vector3df> surface;
    body.getSurfacePositions(surface);
    EXPECT_TRUE(surface.empty());
}

TEST(TetMeshSoftBodyTest, OpenMeshIsReportedAsNotClosed) {
    auto open = uvSphere({ 0.f, 1.f, 0.f }, 0.5f);
    open.triangles.pop_back();
    TetMeshSoftBody body(open);
    EXPECT_FALSE(body.isClosed());
}

TEST(TetMeshSoftBodyTest, BuildAddsAConstraintPerEdgeAndTetrahedron) {
    TetMeshSoftBody body(uvSphere({ 0.f, 1.f, 0.f }, 0.5f));
    ASSERT_TRUE(body.isValid());
    XPBDSolver solver;
    solver.setMesh(&body.getMesh());
    body.build(solver);
    EXPECT_EQ(solver.getConstraintCount(), body.getMesh().edges.size() + body.getMesh().tetrahedra.size());
}

TEST(TetMeshSoftBodyTest, PressureAndShapeMatchingAreOptional) {
    auto params = uvSphere({ 0.f, 1.f, 0.f }, 0.5f);
    params.pressure           = 1.2f;
    params.shapeMatchingAlpha = 0.f;
    TetMeshSoftBody body(params);
    ASSERT_TRUE(body.isValid());
    XPBDSolver solver;
    solver.setMesh(&body.getMesh());
    body.build(solver);
    EXPECT_EQ(solver.getConstraintCount(), body.getMesh().edges.size() + body.getMesh().tetrahedra.size() + 2u);
}

TEST(TetMeshSoftBodyTest, PinFixesTheNodeNearThePinnedVertex) {
    auto params = uvSphere({ 0.f, 1.f, 0.f }, 0.5f);
    params.pins = { 0 };                        // the top vertex
    TetMeshSoftBody body(params);
    ASSERT_TRUE(body.isValid());
    XPBDSolver solver;
    solver.setMesh(&body.getMesh());
    body.build(solver);

    int pinned = -1, count = 0;
    for (size_t i = 0; i < body.getMesh().particles.size(); ++i)
        if (body.getMesh().particles.isPinned(i)) { pinned = static_cast<int>(i); ++count; }
    EXPECT_EQ(count, 1);
    ASSERT_GE(pinned, 0);
    EXPECT_LT(glm::length(body.getMesh().particles.positions[pinned] - Vector3df(0.f, 1.5f, 0.f)), 0.2f);
}

TEST(TetMeshSoftBodyTest, SurfaceVolumeConstraintInflatesATetrahedron) {
    // One closed tetrahedron surface, target volume twice the current one.
    SoftParticleSoA particles;
    for (const Vector3df& p : { Vector3df(0, 0, 0), Vector3df(1, 0, 0), Vector3df(0, 1, 0), Vector3df(0, 0, 1) }) {
        SoftParticle sp;
        sp.position = sp.predicted = p;
        particles.push_back(sp);
    }
    PressureConstraint c;
    c.faces = { { 1, 2, 3 }, { 0, 3, 2 }, { 0, 1, 3 }, { 0, 2, 1 } };   // outward for V > 0
    ASSERT_GT(c.surfaceVolume(particles), 0.f);
    const float rest = c.surfaceVolume(particles);
    c.targetVolume = 2.f * rest;
    c.build(particles.size());
    for (int i = 0; i < 20; ++i) c.project(particles, 0.f);
    SoftParticleSoA after = particles;
    after.positions = particles.predicted;
    EXPECT_NEAR(c.surfaceVolume(after), 2.f * rest, 0.05f * rest);
}

// --- simulation (slow in Debug) ---

TEST(TetMeshSoftBodyTest, DroppedBallKeepsItsVolumeAndStaysAboveTheFloor) {
    SKIP_IN_DEBUG_SLOW();
    auto params = uvSphere({ 0.f, 0.8f, 0.f }, 0.5f);
    params.resolution = 8;
    TetMeshSoftBody body(params);
    ASSERT_TRUE(body.isValid());
    SoftBodySolver solver;
    solver.addBody(&body);
    run(solver, 150);

    float minY = 1e9f;
    for (const auto& p : body.getMesh().particles.positions) {
        ASSERT_TRUE(std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z));
        minY = std::min(minY, p.y);
    }
    EXPECT_GT(minY, -0.02f);
    EXPECT_NEAR(body.getTotalVolume(), body.getRestVolume(), 0.1f * body.getRestVolume());
}

TEST(TetMeshSoftBodyTest, PinnedBallHangsFromThePin) {
    SKIP_IN_DEBUG_SLOW();
    auto params = uvSphere({ 0.f, 2.f, 0.f }, 0.5f);
    params.resolution = 8;
    params.pins = { 0 };
    TetMeshSoftBody body(params);
    ASSERT_TRUE(body.isValid());
    SoftBodySolver solver;
    solver.addBody(&body);
    run(solver, 150);

    std::vector<Vector3df> surface;
    body.getSurfacePositions(surface);
    EXPECT_NEAR(surface[0].y, 2.5f, 0.15f);                 // the pinned top stays
    float minY = 1e9f;
    for (const auto& p : surface) minY = std::min(minY, p.y);
    EXPECT_GT(minY, 0.5f);                                  // the rest hangs, it does not fall to the floor
}

TEST(TetMeshSoftBodyTest, PressureInflatesTheBody) {
    SKIP_IN_DEBUG_SLOW();
    auto params = uvSphere({ 0.f, 5.f, 0.f }, 0.5f);
    params.resolution       = 8;
    params.pressure         = 1.5f;
    params.distAlpha        = 1e-1f;                        // soft cells let the pressure win
    params.volumeAlpha      = 1.f;
    TetMeshSoftBody body(params);
    ASSERT_TRUE(body.isValid());
    SoftBodySolver solver;
    solver.solverParams().gravity = { 0.f, 0.f, 0.f };
    solver.addBody(&body);
    const float before = body.getSurfaceVolume();
    run(solver, 60);
    EXPECT_GT(body.getSurfaceVolume(), 1.1f * before);
}
