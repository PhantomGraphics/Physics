#include "../pch.h"
#include "../../Core/SoftBody/SoftMesh.h"
#include "../../Core/SoftBody/XPBDSolver.h"
#include "../../Core/Common/DistanceConstraint.h"
#include "../../Core/SoftBody/VolumeConstraint.h"
#include <array>
#include <limits>

using namespace Phantom::Physics;
using namespace Phantom::Math;

namespace {

SoftMesh makeSingleParticle(Vector3df pos, float invMass = 1.f) {
    SoftMesh mesh;
    SoftParticle p;
    p.position    = pos;
    p.predicted   = pos;
    p.velocity    = {};
    p.force       = {};
    p.inverseMass = invMass;
    mesh.particles.push_back(p);
    return mesh;
}

SoftMesh makeTwoParticles(Vector3df posA, Vector3df posB) {
    SoftMesh mesh;
    SoftParticle p;
    p.velocity = {}; p.force = {}; p.inverseMass = 1.f;
    p.position = posA; p.predicted = posA; mesh.particles.push_back(p);
    p.position = posB; p.predicted = posB; mesh.particles.push_back(p);
    return mesh;
}

} // namespace

// ------------------------------------------------- pinned particle  ----------

TEST(XPBDSolverTest, InvalidTimeStep_DoesNotCorruptParticles) {
    auto mesh = makeSingleParticle({0.f, 2.f, 0.f});
    XPBDSolver solver;
    solver.setMesh(&mesh);
    for (float dt : {0.f, -0.01f, std::numeric_limits<float>::infinity(),
                     std::numeric_limits<float>::quiet_NaN()}) {
        solver.params().timeStep = dt;
        solver.step();
        EXPECT_EQ(mesh.particles.positions[0].y, 2.f);
        EXPECT_EQ(mesh.particles.velocities[0].y, 0.f);
    }
    solver.params().timeStep = 0.016f;
    for (int substeps : {0, -1}) {
        solver.params().numSubsteps = substeps;
        solver.step();
        EXPECT_EQ(mesh.particles.positions[0].y, 2.f);
    }
    solver.params().numSubsteps = 10;
    solver.step();
    EXPECT_LT(mesh.particles.positions[0].y, 2.f);
}

TEST(XPBDSolverTest, PinnedParticle_DoesNotMove) {
    SoftMesh mesh = makeSingleParticle({0.f, 1.f, 0.f}, 0.f);  // pinned

    XPBDSolver solver;
    solver.setMesh(&mesh);

    for (int i = 0; i < 100; ++i) solver.step();

    EXPECT_NEAR(mesh.particles.positions[0].x, 0.f, 1e-5f);
    EXPECT_NEAR(mesh.particles.positions[0].y, 1.f, 1e-5f);
    EXPECT_NEAR(mesh.particles.positions[0].z, 0.f, 1e-5f);
}

// ------------------------------------------------- free falling particle -----

TEST(XPBDSolverTest, FallingParticle_YDecreases) {
    SoftMesh mesh = makeSingleParticle({0.f, 2.f, 0.f}, 1.f);

    XPBDSolver solver;
    solver.setMesh(&mesh);
    // ~1 second of simulation (60 steps * 0.016)
    for (int i = 0; i < 60; ++i) solver.step();

    EXPECT_LT(mesh.particles.positions[0].y, 1.f);
}

// ------------------------------------------------- distance constraint  ------

TEST(XPBDSolverTest, DistanceConstraint_MaintainsLength) {
    // Two particles 2.0 apart, restLength=1.0, alpha=0 (rigid)
    SoftMesh mesh = makeTwoParticles({0.f, 0.f, 0.f}, {2.f, 0.f, 0.f});

    XPBDSolver solver;
    solver.params().gravity = {0.f, 0.f, 0.f};
    solver.setMesh(&mesh);

    auto dc = std::make_unique<DistanceConstraint>();
    dc->alpha      = 0.f;
    dc->a          = 0;
    dc->b          = 1;
    dc->restLength = 1.f;
    solver.addConstraint(std::move(dc));

    solver.step();

    float d = glm::length(mesh.particles.positions[1] - mesh.particles.positions[0]);
    EXPECT_NEAR(d, 1.f, 1e-3f);
}

// ------------------------------------------------- reset restores position ---

TEST(XPBDSolverTest, Reset_RestoresPosition) {
    SoftMesh mesh = makeSingleParticle({0.f, 5.f, 0.f}, 1.f);

    XPBDSolver solver;
    solver.setMesh(&mesh);

    for (int i = 0; i < 30; ++i) solver.step();

    float yAfterStep = mesh.particles.positions[0].y;
    EXPECT_LT(yAfterStep, 5.f);  // has fallen

    solver.reset();
    EXPECT_NEAR(mesh.particles.positions[0].y, 5.f, 1e-5f);
}

// ------------------------------------------------- constraint count  ---------

TEST(XPBDSolverTest, AddConstraint_CountIncreases) {
    SoftMesh mesh = makeTwoParticles({0.f,0.f,0.f},{1.f,0.f,0.f});

    XPBDSolver solver;
    solver.setMesh(&mesh);

    EXPECT_EQ(solver.getConstraintCount(), 0u);

    auto dc = std::make_unique<DistanceConstraint>();
    dc->a = 0; dc->b = 1; dc->restLength = 1.f;
    solver.addConstraint(std::move(dc));

    EXPECT_EQ(solver.getConstraintCount(), 1u);

    solver.clearConstraints();
    EXPECT_EQ(solver.getConstraintCount(), 0u);
}

TEST(DistanceConstraint, ProjectWithUnequalMassesAndCompliance) {
    auto mesh = makeTwoParticles({0.2f, -0.3f, 1.1f}, {1.4f, 0.8f, -0.6f});
    auto& p = mesh.particles;
    p.inverseMasses = {0.f, 2.f};
    const auto before = p.predicted;
    const auto direction = glm::normalize(before[0] - before[1]);
    DistanceConstraint c;
    c.a = 0; c.b = 1; c.restLength = 0.9f; c.lambda = 0.13f;
    constexpr float alphaHat = 0.4f;
    const float change = -(glm::distance(before[0], before[1]) - c.restLength + alphaHat * c.lambda) / (2.f + alphaHat);
    c.project(p, alphaHat);
    EXPECT_EQ(p.predicted[0], before[0]);
    EXPECT_LT(glm::distance(p.predicted[1], before[1] - 2.f * change * direction), 1e-6f);
    EXPECT_NEAR(c.lambda, 0.13f + change, 1e-6f);
}

TEST(VolumeConstraint, ProjectAgreesWithNumericalVolumeGradient) {
    SoftParticleSoA p;
    p.resize(4);
    p.predicted = {{0.2f, -0.3f, 0.1f}, {1.4f, 0.2f, -0.2f}, {-0.1f, 1.1f, 0.4f}, {0.3f, -0.2f, 1.6f}};
    p.inverseMasses = {0.f, 0.5f, 2.f, 1.f};
    VolumeConstraint c;
    c.a = 0; c.b = 1; c.c = 2; c.d = 3; c.restVolume = 0.2f; c.lambda = -0.07f;
    constexpr float alphaHat = 0.3f;
    // An independent finite-difference gradient checks every component on a skew
    // tetrahedron, including a pinned vertex and accumulated XPBD lambda.
    for (int iteration = 0; iteration < 4; ++iteration) {
        std::array<Vector3dd, 4> x;
        for (int i = 0; i < 4; ++i) x[i] = Vector3dd(p.predicted[i]);
        auto volume = [&] { return glm::dot(x[1] - x[0], glm::cross(x[2] - x[0], x[3] - x[0])) / 6.0; };
        const double error = volume() - c.restVolume;
        std::array<Vector3dd, 4> gradient;
        double weight = 0;
        constexpr double h = 1e-5;
        for (int i = 0; i < 4; ++i) {
            for (int axis = 0; axis < 3; ++axis) {
                const double held = x[i][axis];
                x[i][axis] = held + h;
                const double plus = volume();
                x[i][axis] = held - h;
                const double minus = volume();
                x[i][axis] = held;
                gradient[i][axis] = (plus - minus) / (2 * h);
            }
            weight += p.inverseMasses[i] * glm::dot(gradient[i], gradient[i]);
        }
        const double change = -(error + alphaHat * c.lambda) / (weight + alphaHat);
        const double expectedLambda = c.lambda + change;
        c.project(p, alphaHat);
        for (int i = 0; i < 4; ++i)
            EXPECT_LT(glm::distance(Vector3dd(p.predicted[i]), x[i] + p.inverseMasses[i] * change * gradient[i]), 1e-6);
        EXPECT_NEAR(c.lambda, expectedLambda, 1e-6);
    }
}
