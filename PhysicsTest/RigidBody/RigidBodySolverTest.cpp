#include "../pch.h"
#include "../../Core/RigidBody/RigidBody.h"
#include "../../Core/RigidBody/RigidBodySolver.h"
#include <cmath>

using namespace Phantom::Physics;
using namespace Phantom::Math;

TEST(RigidBodySolverTest, PairMaterialOverridesAreSymmetricAndLocal) {
    SphereShape shape;
    RigidBody a, b, c;
    for (auto* body : {&a, &b, &c}) { body->setShape(&shape); body->setMass(1); }
    a.restitution = .8f; b.restitution = .4f;
    a.friction = .2f; b.friction = .6f; b.rollingResistance = .03f;
    RigidBodySolver solver; solver.addBody(&a); solver.addBody(&b); solver.addBody(&c);
    auto mixed = solver.getContactMaterial(&a, &b);
    EXPECT_FLOAT_EQ(mixed.restitution, .4f); EXPECT_FLOAT_EQ(mixed.friction, .4f);
    EXPECT_FLOAT_EQ(mixed.rollingResistance, .03f);
    ASSERT_TRUE(solver.setContactMaterial(&a, &b, {.9f, .1f, .02f}));
    EXPECT_FLOAT_EQ(solver.getContactMaterial(&b, &a).restitution, .9f);
    EXPECT_FLOAT_EQ(solver.getContactMaterial(&a, &c).restitution, .3f);
    EXPECT_FALSE(solver.setContactMaterial(&a, &a, {.5f, .1f, 0.f}));
    EXPECT_FALSE(solver.setContactMaterial(&a, &b, {1.1f, .1f, 0.f}));
    EXPECT_FLOAT_EQ(solver.getContactMaterial(&a, &b).restitution, .9f);
    solver.reset(); EXPECT_FLOAT_EQ(solver.getContactMaterial(&a, &b).restitution, .9f);
    ASSERT_TRUE(solver.clearContactMaterial(&b, &a));
    EXPECT_FLOAT_EQ(solver.getContactMaterial(&a, &b).restitution, .4f);
    solver.setContactMaterial(&a, &b, {.9f, .1f, .02f});
    solver.clearBodies(); solver.addBody(&a); solver.addBody(&b);
    EXPECT_FLOAT_EQ(solver.getContactMaterial(&a, &b).restitution, .4f);
}

TEST(RigidBodySolverTest, PairRestitutionControlsBounceWithoutChangingOtherPairs) {
    PlaneShape floorShape; SphereShape sphere; sphere.radius = .5f;
    RigidBody floor, ball, other;
    floor.setShape(&floorShape); floor.setMass(0); floor.restitution = 0;
    for (auto* body : {&ball, &other}) {
        body->setShape(&sphere); body->setMass(1); body->restitution = 0;
        body->position = {0.f, .51f, 0.f}; body->linearVelocity = {0.f, -2.f, 0.f};
    }
    other.position.x = 4.f;
    RigidBodySolver solver; solver.params().gravity = {0.f, 0.f, 0.f}; solver.params().baumgarteBeta = 0;
    solver.timeStep = .01f; solver.addBody(&floor); solver.addBody(&ball); solver.addBody(&other);
    ASSERT_TRUE(solver.setContactMaterial(&ball, &floor, {.8f, 0.f, 0.f}));
    solver.stepUnconditional();
    EXPECT_NEAR(ball.linearVelocity.y, 1.6f, 1e-5f);
    EXPECT_NEAR(other.linearVelocity.y, 0.f, 1e-5f);
}

TEST(RigidBodySolverTest, TriggerTransitionsWithinSubstepsHaveNoResponse) {
    BoxShape box; box.halfExtents = {1.f, 1.f, 1.f};
    SphereShape sphere; sphere.radius = .2f;
    RigidBody sensor, ball;
    sensor.setShape(&box); sensor.setMass(0); sensor.isTrigger = true;
    ball.setShape(&sphere); ball.setMass(1);
    ball.position = {-3.f, 0.f, 0.f}; ball.linearVelocity = {60.f, 0.f, 0.f};
    RigidBodySolver solver; solver.params().gravity = {0.f, 0.f, 0.f};
    solver.params().substeps = 20; solver.timeStep = .1f;
    solver.addBody(&sensor); solver.addBody(&ball); solver.stepUnconditional();
    const auto& events = solver.getContactEvents();
    ASSERT_EQ(events.size(), 2u);
    EXPECT_EQ(events[0].kind, RigidBodySolver::ContactEventKind::Begin);
    EXPECT_EQ(events[1].kind, RigidBodySolver::ContactEventKind::End);
    EXPECT_TRUE(events[0].trigger); EXPECT_TRUE(events[1].trigger);
    EXPECT_EQ(events[0].bodyA, 0); EXPECT_EQ(events[0].bodyB, 1);
    EXPECT_NEAR(ball.position.x, 3.f, 1e-5f); EXPECT_FLOAT_EQ(ball.linearVelocity.x, 60.f);
    EXPECT_TRUE(solver.getContacts().empty());
    solver.stepUnconditional(); EXPECT_TRUE(solver.getContactEvents().empty());
}

TEST(RigidBodySolverTest, StaticTriggerPairsAndResetHistory) {
    SphereShape sphere; sphere.radius = 1.f;
    RigidBody a, b;
    a.setShape(&sphere); a.setMass(0); a.isTrigger = true;
    b.setShape(&sphere); b.setMass(0); b.position = {1.f, 0.f, 0.f};
    RigidBodySolver solver; solver.addBody(&a); solver.addBody(&b); solver.saveSnapshot();
    solver.stepUnconditional(); ASSERT_EQ(solver.getContactEvents().size(), 1u);
    solver.stepUnconditional(); EXPECT_TRUE(solver.getContactEvents().empty());
    b.position.x = 4.f; solver.stepUnconditional();
    ASSERT_EQ(solver.getContactEvents().size(), 1u);
    EXPECT_EQ(solver.getContactEvents()[0].kind, RigidBodySolver::ContactEventKind::End);
    solver.reset(); EXPECT_TRUE(solver.getContactEvents().empty());
    solver.stepUnconditional(); ASSERT_EQ(solver.getContactEvents().size(), 1u);
    EXPECT_EQ(solver.getContactEvents()[0].kind, RigidBodySolver::ContactEventKind::Begin);
    solver.clearBodies(); EXPECT_TRUE(solver.getContactEvents().empty());
}

TEST(RigidBodySolverTest, RotatingBox_ImpulseUsesIntegratedInertia) {
    BoxShape shape;
    shape.halfExtents = {1.f, 2.f, 3.f};
    RigidBody body;
    body.setShape(&shape);
    body.setMass(2.f);
    body.angularVelocity = {0.f, 0.f, 4.f};
    RigidBodySolver world;
    world.params().gravity = {0.f, 0.f, 0.f};
    world.timeStep = 0.1f;
    world.addBody(&body);
    world.stepUnconditional();
    const auto before = body.angularVelocity;
    const Vector3df impulse{0.f, 0.f, 1.f};
    const Vector3df point = body.position + Vector3df(1.f, 0.f, 0.f);
    body.applyImpulse(impulse, point);
    const auto actual = body.angularVelocity - before;
    body.updateInertiaTensor();
    const auto expected = body.getInverseInertiaTensorWorld() * glm::cross(point - body.position, impulse);
    EXPECT_NEAR(glm::length(actual - expected), 0.f, 1e-6f);
}

// --------------------------------------------------------------- helpers ----

namespace {

using BodyPool = std::vector<std::unique_ptr<RigidBody>>;

// Returns the plane body pointer.  Plane shape lifetime must outlive world.
// RigidBodySolver only holds a non-owning pointer, so the body itself is kept alive in `pool`
// (which must outlive `world`'s use).
RigidBody* addPlane(RigidBodySolver& world, BodyPool& pool, PlaneShape& shape,
                    float restitution = 0.f, float friction = 0.5f) {
    auto body = std::make_unique<RigidBody>();
    body->setShape(&shape);
    body->setMass(0.f);
    body->restitution = restitution;
    body->friction    = friction;
    RigidBody* ptr = body.get();
    pool.push_back(std::move(body));
    world.addBody(ptr);
    return ptr;
}

RigidBody* addSphere(RigidBodySolver& world, BodyPool& pool, SphereShape& shape,
                     const Vector3df& pos, const Vector3df& vel,
                     float mass, float restitution = 0.f, float friction = 0.5f) {
    auto body = std::make_unique<RigidBody>();
    body->setShape(&shape);
    body->setMass(mass);
    body->position       = pos;
    body->linearVelocity = vel;
    body->restitution    = restitution;
    body->friction       = friction;
    RigidBody* ptr = body.get();
    pool.push_back(std::move(body));
    world.addBody(ptr);
    return ptr;
}

RigidBody* addBox(RigidBodySolver& world, BodyPool& pool, BoxShape& shape,
                  const Vector3df& pos, float mass,
                  float restitution = 0.f, float friction = 0.3f) {
    auto body = std::make_unique<RigidBody>();
    body->setShape(&shape);
    body->setMass(mass);
    body->position    = pos;
    body->restitution = restitution;
    body->friction    = friction;
    RigidBody* ptr = body.get();
    pool.push_back(std::move(body));
    world.addBody(ptr);
    return ptr;
}

} // namespace

// ----------------------------------------- SpherePlane bounce (e=1) --------

TEST(RigidBodySolverTest, SpherePlane_Bounce_VelocityReversed) {
    RigidBodySolver world;
    world.params().gravity        = { 0.f, 0.f, 0.f };  // no gravity
    world.params().solverIterations = 20;
    world.timeStep = 0.016f;

    PlaneShape floorShape;
    floorShape.normal = { 0.f, 1.f, 0.f };
    floorShape.offset = 0.f;

    SphereShape sphereShape;
    sphereShape.radius = 0.5f;

    BodyPool pool;
    addPlane(world, pool, floorShape, 1.0f, 0.f);
    // Sphere center at y=0.51, moving down at -3 m/s.
    // After one step: center at 0.51-3*0.016=0.462, penetration = 0.5-0.462 = 0.038.
    RigidBody* sph = addSphere(world, pool, sphereShape,
                               { 0.f, 0.51f, 0.f }, { 0.f, -3.f, 0.f },
                               1.f, 1.0f, 0.f);

    world.saveSnapshot();
    world.setRunning(true);
    world.step();

    // With e=1 the impulse reverses the velocity from -3 to positive.
    EXPECT_GT(sph->linearVelocity.y, 0.f);
}

// NOTE: SpherePlane_Rest_VelocityNearZero (300-step loop) moved to
// Physics/PhysicsView/scenarios/sphere_drop.json (its SphereDrop preset uses
// this exact floor+sphere setup), which now checks GetBodyPositionY:1 /
// GetBodyVelocityY:1 bounds after enough steps to settle.

// NOTE: BoxStack_ThreeCubes_Stable (300-step loop) moved to
// Physics/PhysicsView/scenarios/stacking.json (its Stacking preset stacks 5
// boxes instead of 3, same physics), which now checks GetBodyPositionY:idx /
// GetBodyVelocityY:idx bounds after Step:300.
