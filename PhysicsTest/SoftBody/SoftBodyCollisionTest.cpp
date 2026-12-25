#include "../pch.h"

#include <algorithm>
#include <cmath>
#include "Physics/Core/RigidBody/RigidBody.h"
#include "Physics/Core/SoftBody/SoftBodySolver.h"
#include "Physics/Core/SoftBody/TetMeshSoftBody.h"
#include "Physics/Core/Collision/TriangleMeshShape.h"
#include "../TestMeshes.h"

using namespace Phantom::Physics;
using Phantom::Math::Vector3df;
using TestMeshes::box;
using TestMeshes::uvSphere;

namespace {

void run(SoftBodySolver& solver, int steps) {
    for (int i = 0; i < steps; ++i) solver.stepUnconditional();
}

void setVelocity(TetMeshSoftBody& body, const Vector3df& v) {
    for (auto& velocity : body.getMesh().particles.velocities) velocity = v;
}

float centroidX(const TetMeshSoftBody& body) {
    double x = 0.0;
    for (const auto& p : body.getMesh().particles.positions) x += p.x;
    return static_cast<float>(x / body.getMesh().particles.size());
}

float surfaceMinY(const TetMeshSoftBody& body) {
    std::vector<Vector3df> s;
    body.getSurfacePositions(s);
    float y = 1e9f;
    for (const auto& p : s) y = std::min(y, p.y);
    return y;
}

float surfaceMaxY(const TetMeshSoftBody& body) {
    std::vector<Vector3df> s;
    body.getSurfacePositions(s);
    float y = -1e9f;
    for (const auto& p : s) y = std::max(y, p.y);
    return y;
}

} // namespace

TEST(SoftBodyCollisionTest, FrictionStopsAFloorColliderSlidingParticle) {
    // One particle on the floor moving sideways: static friction removes the tangential move.
    SoftParticleSoA particles;
    SoftParticle p;
    p.position = { 0.f, 0.f, 0.f };
    p.predicted = { 0.05f, -0.01f, 0.f };       // moved 0.05 sideways and 0.01 into the floor
    particles.push_back(p);

    PlaneCollider frictionless;
    frictionless.resolve(particles, 0);
    EXPECT_NEAR(particles.predicted[0].x, 0.05f, 1e-6f);

    particles.predicted[0] = { 0.05f, -0.01f, 0.f };
    PlaneCollider rough;
    rough.friction = 0.8f;
    rough.resolve(particles, 0);
    // depth 0.01 * mu 0.8 = 0.008 of the 0.05 sideways move is removed
    EXPECT_NEAR(particles.predicted[0].x, 0.042f, 1e-6f);
    EXPECT_NEAR(particles.predicted[0].y, 0.f, 1e-6f);

    particles.predicted[0] = { 0.005f, -0.01f, 0.f };   // a small move is stopped completely
    rough.resolve(particles, 0);
    EXPECT_NEAR(particles.predicted[0].x, 0.f, 1e-6f);
}

TEST(SoftBodyCollisionTest, FrictionSlowsASlidingBlock) {
    SKIP_IN_DEBUG_SLOW();
    auto slide = [](float friction) {
        auto params = box({ 0.f, 0.3f, 0.f }, { 0.3f, 0.3f, 0.3f });
        params.resolution = 6;
        TetMeshSoftBody body(params);
        EXPECT_TRUE(body.isValid());
        SoftBodySolver solver;
        solver.solverParams().damping = 1.f;   // so that only friction slows the block
        solver.params().friction = friction;
        solver.addBody(&body);
        setVelocity(body, { 3.f, 0.f, 0.f });
        run(solver, 90);
        return centroidX(body);
    };
    const float slick = slide(0.f);
    const float rough = slide(0.8f);
    EXPECT_GT(slick, 2.f);                         // 3 m/s for 1.4 s
    // Position-based friction only sees the load each contact node feels itself plus what the
    // constraints carry down, so it is weaker than Coulomb (v^2 / (2 mu g) = 0.58 m): about 0.4x here.
    EXPECT_GT(rough, 0.3f);
    EXPECT_LT(rough, 0.5f * slick);
}

TEST(SoftBodyCollisionTest, BallRestsOnAStaticBox) {
    SKIP_IN_DEBUG_SLOW();
    BoxShape shape;
    shape.halfExtents = { 1.f, 0.25f, 1.f };
    RigidBody table;
    table.position = { 0.f, 0.25f, 0.f };         // the top is at y = 0.5
    table.setShape(&shape);
    table.setMass(0.f);

    auto params = uvSphere({ 0.f, 1.3f, 0.f }, 0.4f);
    params.resolution = 8;
    TetMeshSoftBody ball(params);
    ASSERT_TRUE(ball.isValid());
    SoftBodySolver solver;
    solver.addBody(&ball);
    solver.addRigidBodyCollider(&table);
    run(solver, 150);
    EXPECT_GT(surfaceMinY(ball), 0.5f - 0.05f);
}

TEST(SoftBodyCollisionTest, FastBallDoesNotTunnelThroughAThinTriangleMesh) {
    SKIP_IN_DEBUG_SLOW();
    TriangleMeshShape ground;
    ASSERT_TRUE(ground.build({ { -2.f, 0.f, -2.f }, { 2.f, 0.f, -2.f }, { 2.f, 0.f, 2.f }, { -2.f, 0.f, 2.f } },
                             { 0, 2, 1, 0, 3, 2 }));
    RigidBody body;
    body.setShape(&ground);
    body.setMass(0.f);

    auto fall = [&](float maxDisplacement) {
        auto params = uvSphere({ 0.f, 0.6f, 0.f }, 0.3f);
        params.resolution = 6;
        TetMeshSoftBody ball(params);
        EXPECT_TRUE(ball.isValid());
        SoftBodySolver solver;
        solver.params().floorEnabled = false;
        solver.params().rigidMargin  = 0.03f;      // a mesh only collides within its margin
        solver.solverParams().maxDisplacement = maxDisplacement;
        solver.addBody(&ball);
        solver.addRigidBodyCollider(&body);
        setVelocity(ball, { 0.f, -40.f, 0.f });
        run(solver, 60);
        return surfaceMinY(ball);
    };
    EXPECT_LT(fall(0.f), -0.5f);                   // without the limit the ball goes through
    EXPECT_GT(fall(0.01f), -0.05f);                // with it the ball stays above the mesh
}

TEST(SoftBodyCollisionTest, TwoBallsDoNotInterpenetrate) {
    SKIP_IN_DEBUG_SLOW();
    auto stack = [](bool crossBody) {
        auto lowerParams = uvSphere({ 0.f, 0.35f, 0.f }, 0.35f);
        auto upperParams = uvSphere({ 0.f, 1.2f, 0.05f }, 0.35f);
        lowerParams.resolution = upperParams.resolution = 8;
        TetMeshSoftBody lower(lowerParams), upper(upperParams);
        EXPECT_TRUE(lower.isValid() && upper.isValid());
        SoftBodySolver solver;
        solver.params().crossBodyCollisionEnabled   = crossBody;
        solver.params().crossBodyCollisionThickness = lower.getNodeSpacing();
        solver.params().crossBodyCollisionCellSize  = 2.f * lower.getNodeSpacing();
        solver.addBody(&lower);
        solver.addBody(&upper);
        run(solver, 200);
        // how far the upper ball's underside is above the lower ball's top (negative = overlap)
        return std::make_pair(surfaceMinY(upper) - surfaceMaxY(lower), lower.getNodeSpacing());
    };
    const auto without = stack(false);
    const auto with    = stack(true);
    EXPECT_LT(without.first, -0.2f);                       // they pass through each other
    // Particle-particle contact leaves the surfaces up to about two cells apart from touching.
    EXPECT_GT(with.first, -2.f * with.second);
}
