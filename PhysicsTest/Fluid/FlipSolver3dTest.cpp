#include "Physics/Core/Fluid/FlipSolver3d.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <vector>

using namespace Phantom::Physics;

TEST(FlipSolver3dTest, HydrostaticWaterStaysAtRest)
{
    FlipSettings3d settings;
    settings.nx = 12;
    settings.ny = 8;
    settings.nz = 5;
    settings.cellSize = 0.125;
    FlipSolver3d solver;
    ASSERT_TRUE(solver.initialize(settings, FlipScene::StillWater));
    const auto count = solver.particles().size();
    EXPECT_EQ(count, 8u * settings.nx * (settings.ny / 2) * settings.nz);
    EXPECT_DOUBLE_EQ(solver.totalMass(), settings.density * (1.5 * 0.5 * 0.625));
    for (int step = 0; step < 15; ++step) ASSERT_TRUE(solver.step()) << step;
    EXPECT_EQ(solver.particles().size(), count);
    EXPECT_LT(solver.stats().maxSpeed, 1e-4);
    EXPECT_LT(solver.stats().divergenceAfter, 1e-4);
    EXPECT_TRUE(solver.stats().projectionConverged);
    EXPECT_EQ(solver.u().width(), settings.nx + 1);
    EXPECT_EQ(solver.v().height(), settings.ny + 1);
    EXPECT_EQ(solver.w().depth(), settings.nz + 1);
    EXPECT_GT(solver.pressure().sample({0.3, 0.125, 0.4}), 0.0);
    EXPECT_DOUBLE_EQ(solver.pressure().sample({0.3, 0.8125, 0.4}), 0.0);
}

TEST(FlipSolver3dTest, DepthUniformDamBreakMatches2d)
{
    FlipSettings3d settings;
    settings.nx = 12;
    settings.ny = 8;
    settings.nz = 3;
    settings.cellSize = 0.125;
    FlipSolver planar;
    FlipSolver3d volume;
    ASSERT_TRUE(planar.initialize(settings));
    ASSERT_TRUE(volume.initialize(settings));
    const auto initial = std::vector(volume.particles().begin(), volume.particles().end());
    ASSERT_EQ(volume.particles().size(), planar.particles().size() * 2 * settings.nz);
    for (int step = 0; step < 8; ++step) {
        ASSERT_TRUE(planar.step()) << step;
        ASSERT_TRUE(volume.step()) << step;
    }
    for (std::size_t i = 0; i < initial.size(); ++i) {
        const auto& expected = planar.particles()[i % planar.particles().size()];
        const auto& particle = volume.particles()[i];
        EXPECT_EQ(particle.id, initial[i].id);
        EXPECT_NEAR(particle.position.x, expected.position.x, 1e-5);
        EXPECT_NEAR(particle.position.y, expected.position.y, 1e-5);
        EXPECT_NEAR(particle.position.z, initial[i].position.z, 1e-5);
        EXPECT_NEAR(particle.velocity.x, expected.velocity.x, 1e-4);
        EXPECT_NEAR(particle.velocity.y, expected.velocity.y, 1e-4);
        EXPECT_NEAR(particle.velocity.z, 0.0, 1e-4);
    }
    EXPECT_NEAR(volume.totalMass(), planar.totalMass() * settings.nz * settings.cellSize, 1e-10);
}

TEST(FlipSolver3dTest, LocalizedWaterSpreadsInDepth)
{
    FlipSettings3d settings;
    settings.nx = 12;
    settings.ny = settings.nz = 10;
    settings.cellSize = 0.1;
    FlipSolver3d solver;
    ASSERT_TRUE(solver.initialize(settings));
    std::vector<FlipParticle3d> block;
    for (const auto& particle : solver.particles()) {
        if (particle.position.z < 0.3) block.push_back(particle);
    }
    ASSERT_TRUE(solver.setParticles(block));
    const double mass = solver.totalMass();
    for (int step = 0; step < 25; ++step) ASSERT_TRUE(solver.step()) << step;
    EXPECT_DOUBLE_EQ(solver.totalMass(), mass);
    EXPECT_GT(solver.stats().center.z, 0.165);
    EXPECT_LT(solver.stats().divergenceAfter, 1e-3);
    ASSERT_EQ(solver.particles().size(), block.size());
    for (std::size_t i = 0; i < block.size(); ++i) {
        const auto& p = solver.particles()[i];
        EXPECT_EQ(p.id, block[i].id);
        for (int axis = 0; axis < 3; ++axis) {
            EXPECT_GE(p.position[axis], 0.0);
            EXPECT_LT(p.position[axis], (axis == 0 ? settings.nx : settings.ny) * settings.cellSize);
            EXPECT_TRUE(std::isfinite(p.velocity[axis]));
        }
    }
    const auto walls = [](const StableFluidsGrid3d& field, int axis) {
        const glm::ivec3 size(field.width(), field.height(), field.depth());
        for (int z = 0; z < size.z; ++z) {
            for (int y = 0; y < size.y; ++y) {
                for (int x = 0; x < size.x; ++x) {
                    const auto cell = glm::ivec3(x, y, z);
                    if (cell[axis] == 0 || cell[axis] + 1 == size[axis]) {
                        EXPECT_DOUBLE_EQ(field.values()[(z * size.y + y) * size.x + x], 0.0);
                    }
                }
            }
        }
    };
    walls(solver.u(), 0);
    walls(solver.v(), 1);
    walls(solver.w(), 2);
}

TEST(FlipSolver3dTest, ResumesPendingOutputInterval)
{
    FlipSettings3d settings;
    settings.nx = settings.ny = settings.nz = 8;
    settings.cellSize = 0.125;
    settings.timeStep = 0.1;
    settings.maxSubsteps = 1;
    settings.gravity = 0.0;
    FlipSolver3d solver;
    ASSERT_TRUE(solver.initialize(settings, FlipScene::Empty));
    const FlipParticle3d particle{12, {0.5, 0.5, 0.5}, {0.0, 0.0, 2.0}};
    ASSERT_TRUE(solver.setParticles({&particle, 1}));
    ASSERT_FALSE(solver.step());
    EXPECT_EQ(solver.stats().completedSteps, 0u);
    EXPECT_GT(solver.stats().unprocessedTime, 0.0);
    for (int retry = 0; retry < 20 && solver.stats().completedSteps == 0; ++retry) solver.step();
    EXPECT_EQ(solver.stats().completedSteps, 1u);
    EXPECT_DOUBLE_EQ(solver.stats().time, settings.timeStep);
    EXPECT_GT(solver.particles().front().position.z, particle.position.z);
}

TEST(FlipSolver3dTest, FailedProjectionPreservesParticlesAndTime)
{
    FlipSettings3d settings;
    settings.maxPressureIterations = 1;
    FlipSolver3d solver;
    ASSERT_TRUE(solver.initialize(settings));
    const auto initial = std::vector(solver.particles().begin(), solver.particles().end());
    ASSERT_FALSE(solver.step());
    EXPECT_FALSE(solver.stats().projectionConverged);
    EXPECT_DOUBLE_EQ(solver.stats().time, 0.0);
    EXPECT_DOUBLE_EQ(solver.stats().unprocessedTime, settings.timeStep);
    ASSERT_EQ(solver.particles().size(), initial.size());
    for (std::size_t i = 0; i < initial.size(); ++i) {
        EXPECT_EQ(solver.particles()[i].position, initial[i].position);
        EXPECT_EQ(solver.particles()[i].velocity, initial[i].velocity);
    }
}
