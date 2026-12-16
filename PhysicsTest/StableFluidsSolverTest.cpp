#include "Physics/Core/StableFluidsSolver.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <limits>

using namespace Phantom::Physics;
using Phantom::Math::Vector2dd;

TEST(StableFluidsSolverTest, RectangularMacLayout)
{
	StableFluidsSolver solver;
	ASSERT_TRUE(solver.initialize({32, 16, 0.25, 0.01}));

	auto checkGrid = [](const StableFluidsGrid2d& grid, int width, int height, Vector2dd first) {
		EXPECT_EQ(grid.width(), width);
		EXPECT_EQ(grid.height(), height);
		EXPECT_EQ(grid.values().size(), static_cast<std::size_t>(width * height));
		EXPECT_EQ(grid.samplePosition(0, 0), first);
		const auto last = first + Vector2dd(width - 1, height - 1) * 0.25;
		EXPECT_EQ(grid.samplePosition(width - 1, height - 1), last);
		EXPECT_EQ(grid.gridCoordinates(last), Vector2dd(width - 1, height - 1));
		EXPECT_EQ(grid.gridCoordinates(first + Vector2dd(0.125)), Vector2dd(0.5));
	};
	checkGrid(solver.u(), 33, 16, {0.0, 0.125});
	checkGrid(solver.v(), 32, 17, {0.125, 0.0});
	checkGrid(solver.density(), 32, 16, {0.125, 0.125});
	checkGrid(solver.pressure(), 32, 16, {0.125, 0.125});
}

TEST(StableFluidsSolverTest, ClosedWallsAndReset)
{
	StableFluidsSolver solver;
	ASSERT_TRUE(solver.initialize({32, 16, 0.25, 0.01}));
	const StableFluidsInput input{0, {2.0, 1.0}, 0.5, 1.0, {0.0, 2.0}};
	ASSERT_TRUE(solver.step({&input, 1}));
	ASSERT_TRUE(solver.step());
	EXPECT_EQ(solver.stats().completedSteps, 2u);
	EXPECT_DOUBLE_EQ(solver.u().sample({0.0, 1.2}), 0.0);
	EXPECT_DOUBLE_EQ(solver.u().sample({8.0, 1.2}), 0.0);
	EXPECT_DOUBLE_EQ(solver.v().sample({2.2, 0.0}), 0.0);
	EXPECT_DOUBLE_EQ(solver.v().sample({2.2, 4.0}), 0.0);
	EXPECT_DOUBLE_EQ(solver.density().sample({0.0, 1.2}), solver.density().sample({0.125, 1.2}));
	EXPECT_DOUBLE_EQ(solver.u().sample({2.2, 0.0}), solver.u().sample({2.2, 0.125}));
	EXPECT_DOUBLE_EQ(solver.density().sample({8.0, 4.0}), 0.0);

	solver.reset();
	EXPECT_EQ(solver.stats().completedSteps, 0u);
	EXPECT_EQ(solver.settings().nx, 32);
	EXPECT_DOUBLE_EQ(solver.settings().timeStep, 0.01);
	for (const auto* grid : {&solver.u(), &solver.v(), &solver.density(), &solver.pressure()}) {
		EXPECT_TRUE(std::ranges::all_of(grid->values(), [](double value) { return value == 0.0; }));
	}
	EXPECT_TRUE(solver.step({&input, 1}));
}

TEST(StableFluidsSolverTest, InvalidSettingsAndRecordsPreserveState)
{
	const double nan = std::numeric_limits<double>::quiet_NaN();
	const double inf = std::numeric_limits<double>::infinity();
	StableFluidsSolver solver;
	EXPECT_FALSE(solver.step());
	ASSERT_TRUE(solver.initialize({32, 16, 0.25, 0.01}));
	ASSERT_TRUE(solver.step());
	EXPECT_FALSE(solver.initialize({0, 16, 0.25, 0.01}));
	EXPECT_FALSE(solver.initialize({32, -1, 0.25, 0.01}));
	EXPECT_FALSE(solver.initialize({std::numeric_limits<int>::max(), 16, 0.25, 0.01}));
	EXPECT_FALSE(solver.initialize({32, 16, 0.0, 0.01}));
	EXPECT_FALSE(solver.initialize({32, 16, inf, 0.01}));
	EXPECT_FALSE(solver.initialize({32, 16, 0.25, -0.01}));
	EXPECT_FALSE(solver.initialize({32, 16, 0.25, nan}));
	EXPECT_EQ(solver.u().width(), 33);
	EXPECT_EQ(solver.v().height(), 17);
	EXPECT_EQ(solver.stats().completedSteps, 1u);

	const StableFluidsInput invalid[] = {
		{0, {0.0, 0.0}, 1.0, 0.0, {0.0, 0.0}},
		{1, {nan, 0.0}, 1.0, 0.0, {0.0, 0.0}},
		{1, {0.0, 0.0}, inf, 0.0, {0.0, 0.0}},
		{1, {0.0, 0.0}, 0.0, 0.0, {0.0, 0.0}},
		{1, {0.0, 0.0}, 1.0, nan, {0.0, 0.0}},
		{1, {0.0, 0.0}, 1.0, -1.0, {0.0, 0.0}},
		{1, {0.0, 0.0}, 1.0, 0.0, {0.0, inf}},
	};
	for (const auto& record : invalid) {
		const StableFluidsInput batch[] = {{.step = 1}, record};
		EXPECT_FALSE(solver.step(batch));
		EXPECT_EQ(solver.stats().completedSteps, 1u);
	}
	const StableFluidsInput valid{.step = 1};
	EXPECT_TRUE(solver.step({&valid, 1}));
}
