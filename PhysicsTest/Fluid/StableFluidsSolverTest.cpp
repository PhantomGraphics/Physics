#include "Physics/Core/Fluid/StableFluidsSolver.h"
#include "Physics/Core/Fluid/StableFluidsTransport.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <numeric>
#include <vector>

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
	const StableFluidsInput input{0, {2.0, 1.0}, 0.5};
	ASSERT_TRUE(solver.step({&input, 1}));
	ASSERT_TRUE(solver.step());
	EXPECT_EQ(solver.stats().completedSteps, 2u);
	EXPECT_TRUE(solver.stats().projectionConverged);
	EXPECT_EQ(solver.stats().projectionIterations, 0);
	EXPECT_DOUBLE_EQ(solver.stats().projectionResidualRms, 0.0);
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
	EXPECT_FALSE(solver.initialize({32, 16, 0.25, 0.01, 0}));
	EXPECT_FALSE(solver.initialize({32, 16, 0.25, 0.01, 10, nan}));
	EXPECT_FALSE(solver.initialize({32, 16, 0.25, 0.01, 10, 0.0, -1.0}));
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

namespace {

double divergenceRms(const StableFluidsSolver& solver)
{
	const auto& settings = solver.settings();
	const auto u = solver.u().values();
	const auto v = solver.v().values();
	double sum = 0.0;
	for (int j = 0; j < settings.ny; ++j) {
		for (int i = 0; i < settings.nx; ++i) {
			const auto uFace = static_cast<std::size_t>(j) * (settings.nx + 1) + i;
			const auto vFace = static_cast<std::size_t>(j) * settings.nx + i;
			const double div = (u[uFace + 1] - u[uFace] + v[vFace + settings.nx] - v[vFace]) /
				settings.cellSize;
			sum += div * div;
		}
	}
	return std::sqrt(sum / (static_cast<double>(settings.nx) * settings.ny));
}

void seedSineVelocity(StableFluidsSolver& solver)
{
	const int n = solver.settings().nx;
	const double angle = std::numbers::pi / n;
	// Nonzero wall values also exercise the boundary enforcement in setVelocity.
	std::vector<double> u(solver.u().values().size(), 1.0);
	std::vector<double> v(solver.v().values().size(), -1.0);
	for (int j = 0; j < n; ++j) {
		for (int i = 1; i < n; ++i) {
			u[j * (n + 1) + i] = std::sin(angle * i) * std::cos(2.0 * angle * (j + 0.5));
		}
	}
	for (int j = 1; j < n; ++j) {
		for (int i = 0; i < n; ++i) {
			v[j * n + i] = 0.7 * std::cos(2.0 * angle * (i + 0.5)) * std::sin(angle * j);
		}
	}
	ASSERT_TRUE(solver.setVelocity(u, v));
}

}

TEST(StableFluidsSolverTest, RemovesKnownPressureGradient)
{
	const StableFluidsSettings settings{8, 5, 0.25, 0.01, 8000, 1e-12, 0.0};
	const auto nx = settings.nx;
	const auto ny = settings.ny;
	const auto h = settings.cellSize;
	StableFluidsSolver solver;
	ASSERT_TRUE(solver.initialize(settings));
	std::vector<double> q(nx * ny);
	std::vector<double> u((nx + 1) * ny);
	std::vector<double> v(nx * (ny + 1));
	for (int j = 0; j < ny; ++j) {
		for (int i = 0; i < nx; ++i) {
			q[j * nx + i] = (i * i - j * j + i * j) * 0.01;
		}
	}
	for (int j = 0; j < ny; ++j) {
		for (int i = 0; i < nx; ++i) {
			const int cell = j * nx + i;
			if (i > 0) {
				u[j * (nx + 1) + i] = (q[cell] - q[cell - 1]) / h;
			}
			if (j > 0) {
				v[cell] = (q[cell] - q[cell - nx]) / h;
			}
		}
	}
	ASSERT_TRUE(solver.setVelocity(u, v));
	ASSERT_TRUE(solver.projectVelocity());
	EXPECT_TRUE(solver.stats().projectionConverged);
	EXPECT_LE(solver.stats().projectionRelativeResidual, settings.projectionRelativeTolerance);
	for (double value : solver.u().values()) {
		EXPECT_NEAR(value, 0.0, 1e-11);
	}
	for (double value : solver.v().values()) {
		EXPECT_NEAR(value, 0.0, 1e-11);
	}
	const double mean = std::accumulate(q.begin(), q.end(), 0.0) / q.size();
	const auto pressure = solver.pressure().values();
	for (std::size_t cell = 0; cell < q.size(); ++cell) {
		EXPECT_NEAR(pressure[cell], q[cell] - mean, 1e-11);
	}
	EXPECT_NEAR(std::accumulate(pressure.begin(), pressure.end(), 0.0) / pressure.size(), 0.0, 1e-14);

	solver.reset();
	for (double value : solver.pressure().values()) {
		EXPECT_DOUBLE_EQ(value, 0.0);
	}
}

TEST(StableFluidsSolverTest, ProjectsSineVelocityAtBothResolutions)
{
	for (int n : {32, 64}) {
		SCOPED_TRACE(n);
		StableFluidsSolver solver;
		ASSERT_TRUE(solver.initialize({n, n, 1.0 / n, 0.01}));
		ASSERT_NO_FATAL_FAILURE(seedSineVelocity(solver));
		const double before = divergenceRms(solver);
		ASSERT_GT(before, 0.1);
		ASSERT_TRUE(solver.projectVelocity());
		const double after = divergenceRms(solver);
		EXPECT_LE(after, 0.01 * before);
		EXPECT_NEAR(solver.stats().divergenceRmsBefore, before, 1e-12);
		EXPECT_NEAR(solver.stats().divergenceRmsAfter, after, 1e-12);
		EXPECT_NEAR(solver.stats().divergenceMeanBefore, 0.0, 1e-12);
		EXPECT_TRUE(solver.stats().projectionConverged);
		const auto u = solver.u().values();
		const auto v = solver.v().values();
		for (int j = 0; j < n; ++j) {
			EXPECT_NEAR(u[j * (n + 1)], 0.0, 1e-6);
			EXPECT_NEAR(u[j * (n + 1) + n], 0.0, 1e-6);
		}
		for (int i = 0; i < n; ++i) {
			EXPECT_NEAR(v[i], 0.0, 1e-6);
			EXPECT_NEAR(v[n * n + i], 0.0, 1e-6);
		}
	}
}

TEST(StableFluidsSolverTest, ReportsIterationLimit)
{
	StableFluidsSolver solver;
	ASSERT_TRUE(solver.initialize({32, 32, 1.0 / 32.0, 0.01, 1, 1e-6, 0.0}));
	ASSERT_NO_FATAL_FAILURE(seedSineVelocity(solver));
	ASSERT_TRUE(solver.step());
	EXPECT_EQ(solver.stats().completedSteps, 1u);
	EXPECT_EQ(solver.stats().projectionIterations, 2u);
	EXPECT_FALSE(solver.stats().projectionConverged);
	EXPECT_GT(solver.stats().projectionRelativeResidual, 1e-6);
}

TEST(StableFluidsSolverTest, ProjectsThinGridWithBothMethods)
{
	for (auto projection : {StableFluidsProjection::PreconditionedConjugateGradient,
		StableFluidsProjection::RedBlackGaussSeidel}) {
		SCOPED_TRACE(static_cast<int>(projection));
		StableFluidsSettings settings{1, 9, 0.25};
		settings.projection = projection;
		settings.projectionRelativeTolerance = 0.0;
		settings.projectionAbsoluteTolerance = 1e-10;
		StableFluidsSolver solver;
		ASSERT_TRUE(solver.initialize(settings));
		const double u[18] = {};
		const double v[] = {0.0, 1.0, -0.5, 0.25, 0.0, 0.125, -0.25, 0.5, -1.0, 0.0};
		ASSERT_TRUE(solver.setVelocity(u, v));
		ASSERT_TRUE(solver.projectVelocity());
		EXPECT_TRUE(solver.stats().projectionConverged);
		EXPECT_GT(solver.stats().projectionIterations, 0u);
		EXPECT_LE(solver.stats().divergenceRmsAfter, settings.projectionAbsoluteTolerance);
		EXPECT_NEAR(solver.stats().projectionResidualRms, divergenceRms(solver), 1e-13);
	}
}

TEST(StableFluidsSolverTest, PreservesSolenoidalCirculationAndFreeSlip)
{
	StableFluidsSolver solver;
	ASSERT_TRUE(solver.initialize({2, 2, 0.25, 0.01}));
	const double u[] = {0.0, 1.0, 0.0, 0.0, -1.0, 0.0};
	const double v[] = {0.0, 0.0, -1.0, 1.0, 0.0, 0.0};
	ASSERT_TRUE(solver.setVelocity(u, v));
	ASSERT_TRUE(solver.projectVelocity());
	EXPECT_TRUE(solver.stats().projectionConverged);
	EXPECT_EQ(solver.stats().projectionIterations, 0);
	EXPECT_DOUBLE_EQ(solver.stats().divergenceRmsAfter, 0.0);
	EXPECT_TRUE(std::ranges::equal(solver.u().values(), u));
	EXPECT_TRUE(std::ranges::equal(solver.v().values(), v));
	EXPECT_DOUBLE_EQ(solver.u().sample({0.25, 0.0}), 1.0);
	EXPECT_DOUBLE_EQ(solver.u().sample({0.25, 0.5}), -1.0);
	EXPECT_DOUBLE_EQ(solver.v().sample({0.0, 0.25}), -1.0);
	EXPECT_DOUBLE_EQ(solver.v().sample({0.5, 0.25}), 1.0);
	EXPECT_DOUBLE_EQ(solver.u().sample({0.125, 0.1875}), 0.25);
}

TEST(StableFluidsSolverTest, HonorsAbsoluteTolerance)
{
	StableFluidsSolver solver;
	ASSERT_TRUE(solver.initialize({1, 2, 0.25, 0.01, 1, 0.0, 1e-6}));
	const double u[] = {0.0, 0.0, 0.0, 0.0};
	const double v[] = {0.0, 1e-7, 0.0};
	ASSERT_TRUE(solver.setVelocity(u, v));
	ASSERT_TRUE(solver.projectVelocity());
	EXPECT_TRUE(solver.stats().projectionConverged);
	EXPECT_EQ(solver.stats().projectionIterations, 0);
	EXPECT_NEAR(solver.stats().projectionResidualRms, 4e-7, 1e-15);
	EXPECT_DOUBLE_EQ(solver.v().values()[1], 1e-7);
}

TEST(StableFluidsSolverTest, RejectsInvalidFaceVelocity)
{
	StableFluidsSolver solver;
	ASSERT_TRUE(solver.initialize({1, 2, 0.25, 0.01}));
	const double u[] = {0.0, 0.0, 0.0, 0.0};
	const double v[] = {0.0, 1.0, 0.0};
	ASSERT_TRUE(solver.setVelocity(u, v));
	const double invalidV[] = {0.0, std::numeric_limits<double>::infinity(), 0.0};
	EXPECT_FALSE(solver.setVelocity(u, invalidV));
	EXPECT_FALSE(solver.setVelocity(u, {}));
	EXPECT_DOUBLE_EQ(solver.v().values()[1], 1.0);
	ASSERT_TRUE(solver.projectVelocity());
	EXPECT_TRUE(solver.stats().projectionConverged);
	EXPECT_DOUBLE_EQ(solver.v().values()[1], 0.0);

	ASSERT_TRUE(solver.initialize({1, 1, 0.25, 0.01}));
	ASSERT_TRUE(solver.step());
	EXPECT_EQ(solver.stats().projectionIterations, 0);
}

TEST(StableFluidsSolverTest, AdvectsConstantFieldAndTransportsSmokeTenCells)
{
	using namespace StableFluidsDetail;
	constexpr int nx = 40;
	constexpr int ny = 12;
	StableFluidsSolver solver;
	ASSERT_TRUE(solver.initialize({nx, ny, 1.0, 0.5}));
	const std::vector<double> u(solver.u().values().size(), 1.0);
	const std::vector<double> v(solver.v().values().size(), 0.0);
	ASSERT_TRUE(solver.setVelocity(u, v));
	std::vector<double> density(nx * ny, 2.5), output(density.size());
	ASSERT_TRUE(solver.setDensity(density));
	double distance = 0.0;
	ASSERT_TRUE(advect(solver.density(), solver.u(), solver.v(), 0.5, WallFaces::None, output, distance));
	EXPECT_TRUE(std::ranges::equal(density, output));
	EXPECT_DOUBLE_EQ(distance, 0.5);

	std::ranges::fill(density, 0.0);
	density[5 * nx + 8] = 1.0;
	ASSERT_TRUE(solver.setDensity(density));
	for (int step = 0; step < 20; ++step) {
		ASSERT_TRUE(advect(solver.density(), solver.u(), solver.v(), 0.5, WallFaces::None, output, distance));
		ASSERT_TRUE(solver.setDensity(output));
	}
	double moment = 0.0;
	for (int j = 0; j < ny; ++j) {
		for (int i = 0; i < nx; ++i) {
			moment += output[j * nx + i] * (i + 0.5);
		}
	}
	const double mass = std::accumulate(output.begin(), output.end(), 0.0);
	ASSERT_GT(mass, 0.0);
	EXPECT_NEAR(moment / mass, 18.5, 0.5);
}

TEST(StableFluidsSolverTest, SamplesVelocityAtMidpointDuringBacktrace)
{
	using namespace StableFluidsDetail;
	StableFluidsSolver solver;
	ASSERT_TRUE(solver.initialize({16, 4, 1.0, 0.25}));
	const auto& uGrid = solver.u();
	const auto& scalar = solver.density();
	std::vector<double> u(uGrid.values().size());
	std::vector<double> density(scalar.values().size());
	for (int j = 0; j < uGrid.height(); ++j) {
		for (int i = 0; i < uGrid.width(); ++i) {
			u[j * uGrid.width() + i] = uGrid.samplePosition(i, j).x;
		}
		for (int i = 0; i < scalar.width(); ++i) {
			density[j * scalar.width() + i] = scalar.samplePosition(i, j).x;
		}
	}
	const std::vector<double> v(solver.v().values().size(), 0.0);
	ASSERT_TRUE(solver.setVelocity(u, v));
	ASSERT_TRUE(solver.setDensity(density));
	std::vector<double> output(density.size());
	double distance = 0.0;
	ASSERT_TRUE(advect(scalar, uGrid, solver.v(), 0.25, WallFaces::None, output, distance));
	EXPECT_DOUBLE_EQ(output[16 + 8], 8.5 * (1.0 - 0.25 + 0.25 * 0.25 / 2.0));
}

TEST(StableFluidsSolverTest, ImplicitDiffusionLowersPeakAndPreservesNonnegativity)
{
	using namespace StableFluidsDetail;
	StableFluidsSolver solver;
	ASSERT_TRUE(solver.initialize({9, 7, 1.0, 1.0}));
	std::vector<double> density(solver.density().values().size(), 0.0);
	constexpr int center = 3 * 9 + 4;
	density[center] = 1.0;
	ASSERT_TRUE(solver.setDensity(density));
	auto output = density;
	diffuse(solver.density(), 0.25, 40, WallFaces::None, output);
	EXPECT_GT(output[center - 1], 0.0);
	EXPECT_LT(*std::ranges::max_element(output), 1.0);
	EXPECT_GE(*std::ranges::min_element(output), 0.0);
	EXPECT_NEAR(std::accumulate(output.begin(), output.end(), 0.0), 1.0, 1e-12);
	EXPECT_NEAR(2.0 * output[center] - 0.25 *
		(output[center - 1] + output[center + 1] + output[center - 9] + output[center + 9]), 1.0, 1e-12);
}

TEST(StableFluidsSolverTest, StepAppliesSmokeDiffusionAndBuoyancy)
{
	StableFluidsSettings settings{16, 12, 0.0625, 0.05};
	settings.densityDiffusivity = 0.01;
	StableFluidsSolver passive, buoyant;
	ASSERT_TRUE(passive.initialize(settings));
	settings.buoyancy = 2.0;
	settings.viscosity = 0.001;
	ASSERT_TRUE(buoyant.initialize(settings));
	const StableFluidsInput smoke{0, {0.5, 0.25}, 0.0625, 10.0};
	ASSERT_TRUE(passive.step({&smoke, 1}));
	ASSERT_TRUE(buoyant.step({&smoke, 1}));
	EXPECT_GT(passive.stats().totalDensity, 0.0);
	EXPECT_GT(passive.density().sample({0.5, 0.375}), 0.0);
	EXPECT_DOUBLE_EQ(buoyant.stats().maxTraceDistanceCells, 0.0);
	ASSERT_TRUE(passive.step());
	ASSERT_TRUE(buoyant.step());
	EXPECT_DOUBLE_EQ(passive.stats().maxTraceDistanceCells, 0.0);
	EXPECT_GT(buoyant.stats().maxTraceDistanceCells, 0.0);
	EXPECT_GT(buoyant.v().sample({0.5, 0.25}), 0.0);
	EXPECT_GE(buoyant.stats().minDensity, 0.0);
	EXPECT_DOUBLE_EQ(buoyant.v().sample({0.5, 0.0}), 0.0);
}

TEST(StableFluidsSolverTest, StepRejectsOverflowWithoutChangingFields)
{
	StableFluidsSolver solver;
	ASSERT_TRUE(solver.initialize({8, 8, 0.125, 2.0}));
	const StableFluidsInput smoke{0, {0.5, 0.5}, 0.25, 1.0};
	ASSERT_TRUE(solver.step({&smoke, 1}));
	const auto density = solver.density().values();
	const double max = std::numeric_limits<double>::max();
	const StableFluidsInput invalid{1, {0.5, 0.5}, 0.5, max, {0.0, max}};
	EXPECT_FALSE(solver.step({&invalid, 1}));
	EXPECT_EQ(solver.stats().completedSteps, 1u);
	EXPECT_EQ(solver.density().values().data(), density.data());
	EXPECT_TRUE(std::ranges::all_of(solver.v().values(), [](double value) { return value == 0.0; }));
	ASSERT_TRUE(solver.step());
	EXPECT_EQ(solver.stats().completedSteps, 2u);
}
