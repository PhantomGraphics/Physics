#include "Physics/Core/Fluid/StableFluidsSolver3d.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>

using namespace Phantom::Physics;

TEST(StableFluidsSolver3dTest, RemovesDepthPressureGradient)
{
	for (auto method : {StableFluidsProjection::PreconditionedConjugateGradient,
		StableFluidsProjection::RedBlackGaussSeidel}) {
		StableFluidsSettings3d settings;
		settings.nx = 5;
		settings.ny = 3;
		settings.nz = 7;
		settings.projection = method;
		settings.projectionRelativeTolerance = 1e-9;
		StableFluidsSolver3d solver;
		ASSERT_TRUE(solver.initialize(settings));

		std::vector<double> u(solver.u().values().size(), 0.0);
		std::vector<double> v(solver.v().values().size(), 0.0);
		std::vector<double> w(solver.w().values().size());
		const int plane = settings.nx * settings.ny;
		for (int k = 0; k <= settings.nz; ++k) {
			std::fill_n(w.begin() + k * plane, plane, static_cast<double>(k + 1));
		}
		ASSERT_TRUE(solver.setVelocity(u, v, w));
		EXPECT_EQ(solver.w().values().front(), 0.0);
		EXPECT_EQ(solver.w().values().back(), 0.0);
		ASSERT_TRUE(solver.projectVelocity());
		EXPECT_TRUE(solver.stats().projectionConverged);
		EXPECT_LT(solver.stats().divergenceRmsAfter, 1e-6);
		EXPECT_EQ(solver.stats().completedSteps, 0u);
		for (double speed : solver.w().values()) EXPECT_NEAR(speed, 0.0, 1e-6);
	}
}

TEST(StableFluidsSolver3dTest, DepthUniformStepMatches2d)
{
	StableFluidsSettings3d settings;
	settings.nx = 8;
	settings.ny = 6;
	settings.nz = 4;
	settings.viscosity = 0.001;
	settings.densityDiffusivity = 0.001;
	settings.diffusionIterations = 60;
	settings.buoyancy = 1.0;
	settings.projectionRelativeTolerance = 1e-11;
	settings.projectionAbsoluteTolerance = 1e-12;
	StableFluidsSolver planar;
	StableFluidsSolver3d volume;
	ASSERT_TRUE(planar.initialize(settings));
	ASSERT_TRUE(volume.initialize(settings));

	std::vector<double> u(planar.u().values().size());
	std::vector<double> v(planar.v().values().size(), 0.0);
	std::vector<double> smoke(planar.density().values().size());
	for (std::size_t i = 0; i < u.size(); ++i) u[i] = std::sin(static_cast<double>(i)) * 0.02;
	for (std::size_t i = 0; i < smoke.size(); ++i) smoke[i] = (i % 7) * 0.25;
	const auto extrude = [&](const std::vector<double>& values) {
		std::vector<double> result;
		for (int z = 0; z < settings.nz; ++z) result.insert(result.end(), values.begin(), values.end());
		return result;
	};
	const std::vector<double> w(volume.w().values().size(), 0.0);
	ASSERT_TRUE(planar.setVelocity(u, v));
	ASSERT_TRUE(volume.setVelocity(extrude(u), extrude(v), w));
	ASSERT_TRUE(planar.setDensity(smoke));
	ASSERT_TRUE(volume.setDensity(extrude(smoke)));
	ASSERT_TRUE(planar.step());
	ASSERT_TRUE(volume.step());
	EXPECT_TRUE(volume.stats().projectionConverged);
	const auto compare = [](std::span<const double> planar, std::span<const double> volume) {
		for (std::size_t i = 0; i < volume.size(); ++i) EXPECT_NEAR(volume[i], planar[i % planar.size()], 1e-8);
	};
	compare(planar.u().values(), volume.u().values());
	compare(planar.v().values(), volume.v().values());
	compare(planar.density().values(), volume.density().values());
	for (double speed : volume.w().values()) EXPECT_NEAR(speed, 0.0, 1e-8);
	EXPECT_NEAR(volume.stats().totalDensity,
		planar.stats().totalDensity * settings.nz * settings.cellSize, 1e-10);
}

TEST(StableFluidsSolver3dTest, InjectsAndDiffusesSmokeInDepth)
{
	StableFluidsSettings3d settings;
	settings.nx = settings.ny = settings.nz = 5;
	settings.cellSize = 1.0;
	settings.densityDiffusivity = 1.0;
	StableFluidsSolver3d solver;
	ASSERT_TRUE(solver.initialize(settings));
	StableFluidsInput3d source{0, {2.5, 2.5, 2.5}, 0.75, 1.0};
	ASSERT_TRUE(solver.step({&source, 1}));
	const double center = solver.density().sample(source.center);
	const double adjacent = solver.density().sample({2.5, 2.5, 3.5});
	EXPECT_GT(center, adjacent);
	EXPECT_GT(adjacent, 0.0);
	EXPECT_NEAR(solver.density().sample({2.5, 2.5, 3.0}), (center + adjacent) * 0.5, 1e-12);
	EXPECT_NEAR(solver.stats().totalDensity, settings.timeStep, 1e-10);
	EXPECT_FALSE(solver.step({&source, 1}));
	source.step = 1;
	source.densityRate = std::numeric_limits<double>::infinity();
	EXPECT_FALSE(solver.step({&source, 1}));
	EXPECT_DOUBLE_EQ(solver.density().sample(source.center), center);
	EXPECT_EQ(solver.stats().completedSteps, 1u);
	solver.reset();
	EXPECT_EQ(solver.stats().completedSteps, 0u);
	EXPECT_DOUBLE_EQ(solver.density().sample(source.center), 0.0);
}

TEST(StableFluidsSolver3dTest, AdvectsSmokeAlongDepth)
{
	StableFluidsSettings3d settings;
	settings.nx = settings.ny = settings.nz = 9;
	settings.cellSize = 1.0;
	settings.timeStep = 0.2;
	StableFluidsSolver3d solver;
	ASSERT_TRUE(solver.initialize(settings));
	StableFluidsInput3d source{0, {4.5, 4.5, 4.5}, 0.75, 1.0};
	ASSERT_TRUE(solver.step({&source, 1}));
	source.step = 1;
	source.radius = 2.5;
	source.densityRate = 0.0;
	source.acceleration.z = 5.0;
	ASSERT_TRUE(solver.step({&source, 1}));
	EXPECT_TRUE(solver.stats().projectionConverged);
	EXPECT_GT(solver.stats().maxTraceDistanceCells, 0.0);
	EXPECT_GT(solver.density().sample({4.5, 4.5, 5.5}), 0.0);
	EXPECT_GT(solver.density().sample({4.5, 4.5, 5.5}), solver.density().sample({4.5, 4.5, 3.5}));
}
