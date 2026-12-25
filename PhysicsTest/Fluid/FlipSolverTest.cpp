#include "../../Core/Fluid/FlipSolver.h"

#include <gtest/gtest.h>

namespace Phantom::Physics {

TEST(FlipSolverTest, SeedAndReset)
{
    FlipSolver solver;
    ASSERT_TRUE(solver.initialize({}, FlipScene::StillWater));
    EXPECT_EQ(solver.particles().size(), 16384u);
    EXPECT_DOUBLE_EQ(solver.totalMass(), 1000.0);
    solver.reset(FlipScene::DamBreak);
    ASSERT_EQ(solver.particles().size(), 6144u);
    const auto first = solver.particles().front();
    ASSERT_TRUE(solver.step());
    solver.reset(FlipScene::DamBreak);
    EXPECT_EQ(solver.particles().front().id, first.id);
    EXPECT_EQ(solver.particles().front().position, first.position);
    EXPECT_EQ(solver.stats().completedSteps, 0u);
    solver.reset(FlipScene::Empty);
    ASSERT_TRUE(solver.step());
    EXPECT_EQ(solver.stats().completedSteps, 1u);
}

TEST(FlipSolverTest, ParticleGridTransfer)
{
    for (const double ratio : {0.0, 0.3, 1.0}) {
        FlipSettings settings;
        settings.nx = settings.ny = 8;
        settings.cellSize = 1.0;
        settings.flipRatio = ratio;
        settings.gravity = 0.0;
        FlipSolver solver;
        ASSERT_TRUE(solver.initialize(settings, FlipScene::Empty));
        const FlipParticle uniform[] = {{0, {4.0, 4.0}, {1, 2}}};
        ASSERT_TRUE(solver.setParticles(uniform));
        ASSERT_TRUE(solver.step());
        EXPECT_NEAR(solver.particles()[0].velocity.x, 1.0, 1e-6);
        EXPECT_NEAR(solver.particles()[0].velocity.y, 2.0, 1e-6);

        // Coincident particles with opposite velocities transfer zero net momentum.
        const FlipParticle particles[] = {{0, {4.25, 4.25}, {1, 2}}, {1, {4.25, 4.25}, {-1, -2}}};
        ASSERT_TRUE(solver.setParticles(particles));
        ASSERT_TRUE(solver.step());
        EXPECT_NEAR(solver.particles()[0].velocity.x, ratio, 1e-12);
        EXPECT_NEAR(solver.particles()[0].velocity.y, 2 * ratio, 1e-12);
        EXPECT_EQ(solver.particles()[0].position, particles[0].position);
    }
}

TEST(FlipSolverTest, HydrostaticAndClosedPressure)
{
    FlipSettings settings;
    settings.nx = 32;
    settings.ny = 16;
    settings.cellSize = 1.0 / 16.0;
    FlipSolver solver;
    ASSERT_TRUE(solver.initialize(settings, FlipScene::StillWater));
    for (int i = 0; i < 300; ++i) {
        ASSERT_TRUE(solver.step());
        EXPECT_LE(solver.stats().divergenceAfter, solver.stats().divergenceBefore * 0.01);
    }
    EXPECT_LE(solver.stats().maxSpeed, 0.01);
    EXPECT_GT(solver.pressure().sample({0.5, settings.cellSize / 2}), 0.0);

    settings.nx = 1;
    settings.ny = 2;
    ASSERT_TRUE(solver.initialize(settings, FlipScene::Empty));
    const FlipParticle filled[] = {{0, {0.02, 0.02}, {}}, {1, {0.02, 0.09}, {}}};
    ASSERT_TRUE(solver.setParticles(filled));
    ASSERT_TRUE(solver.step());
    EXPECT_NEAR(solver.stats().maxSpeed, 0.0, 1e-12);
    EXPECT_NEAR(solver.pressure().values()[0] + solver.pressure().values()[1], 0.0, 1e-12);
}

TEST(FlipSolverTest, DisconnectedDropsAndResume)
{
    FlipSettings settings;
    settings.nx = settings.ny = 8;
    settings.cellSize = 1.0;
    settings.timeStep = 0.1;
    settings.maxSubsteps = 1;
    FlipSolver solver;
    ASSERT_TRUE(solver.initialize(settings, FlipScene::Empty));
    const FlipParticle drops[] = {{0, {2.5, 2.5}, {10, 0}}, {1, {5.5, 5.5}, {10, 0}}};
    ASSERT_TRUE(solver.setParticles(drops));
    EXPECT_FALSE(solver.step());
    EXPECT_GT(solver.stats().unprocessedTime, 0.0);
    for (int i = 0; i < 20 && solver.stats().completedSteps == 0; ++i) solver.step();
    EXPECT_EQ(solver.stats().completedSteps, 1u);
    EXPECT_NEAR(solver.stats().time, settings.timeStep, 1e-12);
    EXPECT_DOUBLE_EQ(solver.stats().unprocessedTime, 0.0);
    EXPECT_TRUE(solver.stats().projectionConverged);
    EXPECT_EQ(solver.particles().size(), 2u);
    EXPECT_NEAR(solver.particles()[0].velocity.y, -0.981, 1e-8);
}

}
