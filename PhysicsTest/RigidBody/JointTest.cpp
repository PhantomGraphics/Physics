#include "../pch.h"
#include "../../Core/RigidBody/RigidBodySolver.h"
#include "Physics/World/RigidBodyWorld.h"
#include "Physics/World/Commands/RigidBodyCommandDispatcher.h"
#include <limits>
#include <cmath>

using namespace Phantom::Physics;
using V = Phantom::Math::Vector3df;

namespace {
std::optional<JointId> addJoint(RigidBodySolver& solver, JointType type, RigidBody* a, RigidBody* b,
                              V anchor = V(0,4,0), bool collide = false) {
    JointParams base; base.bodyA = a; base.bodyB = b; base.collideConnected = collide;
    switch (type) {
    case JointType::Distance: {
        DistanceJointParams p; static_cast<JointParams&>(p) = base;
        p.anchorA = a->position; p.anchorB = anchor; p.distance = glm::length(a->position - anchor);
        return solver.addDistanceJoint(p);
    }
    case JointType::Ball: {
        BallJointParams p; static_cast<JointParams&>(p) = base; p.anchor = anchor;
        return solver.addBallJoint(p);
    }
    case JointType::Hinge: {
        HingeJointParams p; static_cast<JointParams&>(p) = base; p.anchor = anchor; p.axis = {0,0,1};
        return solver.addHingeJoint(p);
    }
    case JointType::Fixed: {
        FixedJointParams p; static_cast<JointParams&>(p) = base; p.anchor = anchor;
        return solver.addFixedJoint(p);
    }
    }
    return std::nullopt;
}
struct Bodies {
    SphereShape shape;
    RigidBody a, b;
    RigidBodySolver solver;
    Bodies() {
        shape.radius = .2f;
        for (auto* body : {&a,&b}) { body->setShape(&shape); body->setMass(1.f); solver.addBody(body); }
        a.position = {0,3,0}; b.position = {0,4,0}; b.setMass(0);
        solver.timeStep = 1.f/120.f; solver.params().solverIterations = 20;
    }
};
}

class JointTest : public ::testing::TestWithParam<std::tuple<JointType, bool>> {};
TEST_P(JointTest, MaintainsConstraintForTenSecondsAndAllowsFreeMotion) {
    Bodies f;
    const auto [type, world] = GetParam();
    auto id = addJoint(f.solver, type, &f.a, world ? nullptr : &f.b);
    ASSERT_TRUE(id);
    f.a.linearVelocity = {1,0,0}; f.a.angularVelocity = {0,0,1};
    float maxError = 0, maxAngle = 0, maxDisplacement = 0;
    for (int i = 0; i < 1200; ++i) {
        f.solver.stepUnconditional();
        auto s = f.solver.getJointState(*id); ASSERT_TRUE(s);
        maxError = std::max(maxError, s->positionError);
        maxAngle = std::max(maxAngle, s->angularError);
        maxDisplacement = std::max(maxDisplacement, std::abs(f.a.position.x));
        ASSERT_TRUE(std::isfinite(glm::length(f.a.linearVelocity)));
        ASSERT_TRUE(std::isfinite(glm::length(f.a.angularVelocity)));
        ASSERT_TRUE(std::isfinite(s->positionError)); ASSERT_TRUE(std::isfinite(s->angularError));
    }
    EXPECT_LT(maxError, .01f); EXPECT_LT(maxAngle, .01f);
    if (type != JointType::Fixed) EXPECT_GT(maxDisplacement, .05f);
    if (type == JointType::Fixed) EXPECT_LT(glm::length(f.a.position - V(0,3,0)), .01f);
}
INSTANTIATE_TEST_SUITE_P(AllTypesAndEndpoints, JointTest,
    ::testing::Combine(::testing::Values(JointType::Distance, JointType::Ball, JointType::Hinge, JointType::Fixed),
                       ::testing::Bool()));

TEST(JointTest, DynamicPairPreservesMomentumAndRelativeFixedPose) {
    Bodies f; f.b.setMass(3); f.solver.params().gravity = V(0);
    f.a.orientation = glm::angleAxis(.6f, glm::normalize(V(1,2,3)));
    const auto initial = glm::inverse(f.b.orientation) * f.a.orientation;
    auto id = addJoint(f.solver, JointType::Fixed, &f.a, &f.b); ASSERT_TRUE(id);
    f.a.applyForce({12,0,0}); f.b.applyTorque({1,2,3});
    for (int i=0; i<1200; ++i) f.solver.stepUnconditional();
    auto state = f.solver.getJointState(*id); ASSERT_TRUE(state);
    EXPECT_LT(state->positionError,.01f); EXPECT_LT(state->angularError,.01f);
    EXPECT_NEAR((f.a.mass*f.a.linearVelocity + f.b.mass*f.b.linearVelocity).x, 12.f/120.f, 1e-4f);
    EXPECT_GT(std::abs(glm::dot(initial, glm::inverse(f.b.orientation)*f.a.orientation)), .9999f);
}

TEST(JointTest, AllTypesConnectTwoMovingBodies) {
    for (auto type : {JointType::Distance,JointType::Ball,JointType::Hinge,JointType::Fixed}) {
        Bodies f; f.b.setMass(3.f); f.solver.params().gravity=V(0);
        auto id=addJoint(f.solver,type,&f.a,&f.b); ASSERT_TRUE(id);
        f.a.linearVelocity={.3f,0,0}; f.b.angularVelocity={0,0,.2f};
        for(int i=0;i<1200;++i) {
            f.solver.stepUnconditional(); const auto s=f.solver.getJointState(*id);
            ASSERT_TRUE(s); ASSERT_LT(s->positionError,.01f); ASSERT_LT(s->angularError,.01f);
        }
    }
}

TEST(JointTest, HingeAllowsAxialTorqueAndRejectsTransverseTorque) {
    Bodies f; f.solver.params().gravity = V(0); f.a.position = {0,4,0};
    f.b.position = {10,4,0};
    auto id = addJoint(f.solver, JointType::Hinge, &f.a, nullptr); ASSERT_TRUE(id);
    for (int i=0; i<1200; ++i) { f.a.applyTorque({.001f,.001f,.001f}); f.solver.stepUnconditional(); }
    EXPECT_GT(std::abs(f.a.angularVelocity.z), .1f);
    EXPECT_LT(glm::length(V(f.a.angularVelocity.x,f.a.angularVelocity.y,0)), .01f);
    EXPECT_LT(f.solver.getJointState(*id)->angularError, .01f);
}

TEST(JointTest, HingeRecoversFromAntiparallelAxesAndFixedFromHalfTurn) {
    for (auto type : {JointType::Hinge, JointType::Fixed}) {
        Bodies f; f.a.position = {0,4,0}; f.solver.params().gravity = V(0);
        auto id = addJoint(f.solver, type, &f.a, nullptr); ASSERT_TRUE(id);
        f.a.orientation = glm::angleAxis(3.14159265358979323846f, V(1,0,0));
        for (int i=0; i<200; ++i) f.solver.stepUnconditional();
        EXPECT_LT(f.solver.getJointState(*id)->angularError, .001f);
    }
}

TEST(JointTest, ValidatesInputsAndPreservesIdsAcrossResetAndClear) {
    Bodies f; BallJointParams p;
    EXPECT_FALSE(f.solver.addBallJoint(p));
    p.bodyA = &f.a; p.bodyB = &f.a; EXPECT_FALSE(f.solver.addBallJoint(p));
    RigidBody unregistered; p.bodyB = &unregistered; EXPECT_FALSE(f.solver.addBallJoint(p));
    p.bodyA = &f.b; p.bodyB = nullptr; EXPECT_FALSE(f.solver.addBallJoint(p));
    p.bodyA = &f.a; p.anchor.x = std::numeric_limits<float>::quiet_NaN(); EXPECT_FALSE(f.solver.addBallJoint(p));
    HingeJointParams h; h.bodyA = &f.a; h.axis = V(0); EXPECT_FALSE(f.solver.addHingeJoint(h));
    DistanceJointParams d; d.bodyA = &f.a; d.distance = 0; EXPECT_FALSE(f.solver.addDistanceJoint(d));
    d.distance = std::numeric_limits<float>::infinity(); EXPECT_FALSE(f.solver.addDistanceJoint(d));
    f.solver.saveSnapshot();
    auto id = addJoint(f.solver, JointType::Fixed, &f.a, nullptr); ASSERT_TRUE(id);
    for(int i=0;i<30;++i) f.solver.stepUnconditional();
    f.solver.reset(); EXPECT_TRUE(f.solver.getJointState(*id)); EXPECT_EQ(f.a.position, V(0,3,0));
    EXPECT_TRUE(f.solver.removeJoint(*id)); EXPECT_FALSE(f.solver.removeJoint(*id));
    auto next = addJoint(f.solver, JointType::Ball, &f.a, nullptr); ASSERT_TRUE(next); EXPECT_GT(*next,*id);
    f.solver.clearBodies(); EXPECT_TRUE(f.solver.getJoints().empty());
    f.solver.addBody(&f.a);
    auto last = addJoint(f.solver, JointType::Ball, &f.a, nullptr); ASSERT_TRUE(last); EXPECT_GT(*last,*next);
}

TEST(JointTest, CollisionFilterCoversTriggersMultipleJointsAndRemoval) {
    for (bool trigger : {false,true}) {
        Bodies f; f.b.position = f.a.position; f.b.isTrigger = trigger;
        f.solver.params().gravity = V(0);
        auto id = addJoint(f.solver, JointType::Ball, &f.a, &f.b, f.a.position); ASSERT_TRUE(id);
        auto other = addJoint(f.solver, JointType::Ball, &f.a, &f.b, f.a.position, true); ASSERT_TRUE(other);
        f.solver.stepUnconditional();
        EXPECT_TRUE(f.solver.getContacts().empty()); EXPECT_TRUE(f.solver.getContactEvents().empty());
        f.solver.removeJoint(*id); f.solver.stepUnconditional();
        ASSERT_FALSE(f.solver.getContactEvents().empty());
        EXPECT_EQ(f.solver.getContactEvents()[0].kind, RigidBodySolver::ContactEventKind::Begin);
        EXPECT_EQ(f.solver.getContacts().empty(), trigger);
    }
}

TEST(JointTest, CollapsedDistanceAndSubstepsStayFinite) {
    Bodies f; f.solver.params().substeps = 4;
    DistanceJointParams p; p.bodyA=&f.a; p.anchorA=f.a.position; p.anchorB=f.a.position; p.distance=1;
    auto id=f.solver.addDistanceJoint(p); ASSERT_TRUE(id);
    for(int i=0;i<1200;++i) f.solver.stepUnconditional();
    EXPECT_LT(f.solver.getJointState(*id)->positionError,.01f);
}

TEST(JointTest, FiveLinkChainSupportsLoadAndFloorContact) {
    RigidBodySolver solver; solver.timeStep=1.f/120.f; solver.params().solverIterations=20; solver.params().substeps=4;
    SphereShape shape; shape.radius=.2f; PlaneShape plane;
    std::array<RigidBody,5> links;
    for(size_t i=0;i<links.size();++i) {
        auto& body=links[i]; body.setShape(&shape); body.setMass(i==4 ? 3.f : 1.f);
        body.position={0,4.f-static_cast<float>(i)*.8f,0}; solver.addBody(&body);
        BallJointParams p; p.bodyA=&body; p.bodyB=i ? &links[i-1] : nullptr;
        p.anchor=body.position+V(0,.4f,0); ASSERT_TRUE(solver.addBallJoint(p));
    }
    RigidBody floor; floor.setShape(&plane); floor.setMass(0); plane.offset=.6f; solver.addBody(&floor);
    bool hadContact=false;
    for(int i=0;i<1200;++i) {
        solver.stepUnconditional(); hadContact |= !solver.getContacts().empty();
        for(const auto& j:solver.getJoints()) ASSERT_LT(j.positionError,.01f);
    }
    EXPECT_TRUE(hadContact); EXPECT_GT(links.back().position.y,plane.offset + shape.radius - .01f);
}

TEST(JointTest, CommandLifecycleAndWireVisibility) {
    PhysicsSolver physics; Phantom::RigidBodyWorld world(physics);
    Phantom::RigidBodyCommandDispatcher dispatcher; dispatcher.setWorld(&world);
    const auto run = [&](const std::string& command) {
        dispatcher.dispatch(command); dispatcher.processQueue(); auto responses=dispatcher.collectResponses();
        EXPECT_EQ(responses.size(),1u); return responses.empty() ? std::string() : responses.front();
    };
    EXPECT_EQ(run("AddSphere:0:3:0:0.2:1"),"OK");
    EXPECT_EQ(run("AddHingeJoint:0:-1:0:4:0:0:0:1"),"Joint:1");
    EXPECT_EQ(run("GetJointCount"),"Count:1");
    EXPECT_NE(run("GetJointState:1").find("\"type\":\"Hinge\""),std::string::npos);
    const auto visible=world.buildWireData().indices.size();
    EXPECT_LT(world.buildWireData(false).indices.size(),visible);
    EXPECT_EQ(run("SetJointVisible:false"),"OK"); EXPECT_LT(world.buildWireData().indices.size(),visible);
    EXPECT_TRUE(world.buildWireData(false).indices.empty());
    EXPECT_EQ(run("SetJointVisible:true"),"OK"); EXPECT_EQ(world.buildWireData().indices.size(),visible);
    for(const auto& bad:{"AddBallJoint:0:0:0:0:0","AddBallJoint:1:-1:0:0:0","AddHingeJoint:0:-1:0:0:0:0:0:0",
                        "AddDistanceJoint:0:-1:0:0:0:0:0:0:-1","AddFixedJoint:0:-1:nan:0:0",
                        "RemoveJoint:-1","RemoveJoint:18446744073709551616","SetJointVisible:yes"})
        EXPECT_EQ(run(bad).find("Error:"),0u) << bad;
    EXPECT_EQ(run("Reset"),"OK"); EXPECT_EQ(run("GetJointCount"),"Count:1");
    EXPECT_EQ(run("RemoveJoint:1"),"OK"); EXPECT_EQ(run("GetJointState:1"),"Error:joint not found");
    EXPECT_EQ(run("AddBallJoint:0:-1:0:4:0"),"Joint:2");
    EXPECT_EQ(run("ClearJoints"),"OK"); EXPECT_EQ(run("GetJointCount"),"Count:0");
    EXPECT_EQ(run("AddFixedJoint:0:-1:0:4:0"),"Joint:3");
    world.clear(); EXPECT_TRUE(physics.rigidSolver().getJoints().empty());
}
