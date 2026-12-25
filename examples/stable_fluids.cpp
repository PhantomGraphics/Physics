#include "Physics/Core/Fluid/StableFluidsSolver.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <string_view>

namespace {

constexpr int sourceSteps = 120;
constexpr int totalSteps = 600;

struct Summary {
	double densityAtSourceEnd = 0.0;
	double peakAtSourceEnd = 0.0;
	double finalDensity = 0.0;
	double finalPeak = 0.0;
	double minDensity = 0.0;
	double maxTraceCells = 0.0;
	double finalDivergenceRms = 0.0;
	std::uint64_t projectionIterations = 0;
	int unconvergedSteps = 0;
	std::size_t nonFiniteValues = 0;

	bool operator==(const Summary&) const = default;
};

bool run(Summary& summary, Phantom::Physics::StableFluidsProjection projection, double& projectionMs)
{
	using namespace Phantom::Physics;
	StableFluidsSettings settings{128, 128, 1.0 / 128.0, 1.0 / 60.0};
	settings.viscosity = 1e-5;
	settings.densityDiffusivity = 2e-5;
	settings.buoyancy = 0.08;
	settings.diffusionIterations = 12;
	settings.projectionAbsoluteTolerance = 0.003;
	settings.projection = projection;
	StableFluidsSolver solver;
	if (!solver.initialize(settings)) {
		return false;
	}

	StableFluidsInput source{0, {0.5, 0.14}, 0.075, 1.0, {0.04, 0.3}};
	for (int step = 0; step < totalSteps; ++step) {
		source.step = step;
		const std::span<const StableFluidsInput> inputs = step < sourceSteps
			? std::span<const StableFluidsInput>(&source, 1) : std::span<const StableFluidsInput>();
		StableFluidsStepTiming timing;
		if (!solver.step(inputs, &timing)) {
			std::cerr << "Step " << step << " failed\n";
			return false;
		}
		projectionMs += timing.projectionMs;
		for (const auto* field : {&solver.u(), &solver.v(), &solver.density(), &solver.pressure()}) {
			summary.nonFiniteValues += std::ranges::count_if(field->values(),
				[](double value) { return !std::isfinite(value); });
		}
		const auto& stats = solver.stats();
		summary.minDensity = std::min(summary.minDensity, stats.minDensity);
		summary.maxTraceCells = std::max(summary.maxTraceCells, stats.maxTraceDistanceCells);
		summary.projectionIterations += stats.projectionIterations;
		summary.unconvergedSteps += !stats.projectionConverged;
		if (step + 1 == sourceSteps) {
			summary.densityAtSourceEnd = stats.totalDensity;
			summary.peakAtSourceEnd = stats.peakDensity;
		}
	}
	summary.finalDensity = solver.stats().totalDensity;
	summary.finalPeak = solver.stats().peakDensity;
	summary.finalDivergenceRms = solver.stats().divergenceRmsAfter;
	return true;
}

}

int main(int argc, char** argv)
{
	using Phantom::Physics::StableFluidsProjection;
	auto projection = StableFluidsProjection::PreconditionedConjugateGradient;
	if (argc == 2 && std::string_view(argv[1]) == "--red-black") {
		projection = StableFluidsProjection::RedBlackGaussSeidel;
	} else if (argc != 1) {
		std::cerr << "Usage: stable_fluids_example [--red-black]\n";
		return 1;
	}
	const auto start = std::chrono::steady_clock::now();
	Summary first, replay;
	double projectionMs = 0.0;
	if (!run(first, projection, projectionMs) || !run(replay, projection, projectionMs)) {
		return 1;
	}
	const auto seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
	const bool matches = first == replay;
	std::cout << std::setprecision(10)
		<< "total_density_step_120=" << first.densityAtSourceEnd << '\n'
		<< "total_density_step_600=" << first.finalDensity << '\n'
		<< "total_density_change=" << first.finalDensity - first.densityAtSourceEnd << '\n'
		<< "peak_density_step_120=" << first.peakAtSourceEnd << '\n'
		<< "peak_density_step_600=" << first.finalPeak << '\n'
		<< "peak_density_change=" << first.finalPeak - first.peakAtSourceEnd << '\n'
		<< "minimum_density=" << first.minDensity << '\n'
		<< "max_trace_cells=" << first.maxTraceCells << '\n'
		<< "final_divergence_rms=" << first.finalDivergenceRms << '\n'
		<< "projection_iterations=" << first.projectionIterations << '\n'
		<< "mean_projection_ms_per_step=" << projectionMs / (2 * totalSteps) << '\n'
		<< "unconverged_steps=" << first.unconvergedSteps << '\n'
		<< "non_finite_values=" << first.nonFiniteValues << '\n'
		<< "replay_exact_match=" << std::boolalpha << matches << '\n'
		<< "seconds_for_two_runs=" << seconds << '\n';
	return matches && first.unconvergedSteps == 0 && first.nonFiniteValues == 0 && first.minDensity >= -1e-6 &&
		first.densityAtSourceEnd > 0.0 && first.finalPeak < first.peakAtSourceEnd ? 0 : 1;
}
