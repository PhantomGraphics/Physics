#include "StableFluidsSolver.h"

#include <chrono>
#include "StableFluidsTransport.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <utility>

namespace Phantom::Physics {
namespace {

bool isFinite(const Math::Vector2dd& value)
{
	return std::isfinite(value.x) && std::isfinite(value.y);
}

bool isFiniteScalar(double value)
{
	return std::isfinite(value);
}

double diffusionCoefficient(double diffusivity, const StableFluidsSettings& settings)
{
	if (diffusivity == 0.0) {
		return 0.0;
	}
	return (diffusivity / settings.cellSize) * (settings.timeStep / settings.cellSize);
}

}

StableFluidsGrid2d::StableFluidsGrid2d(int width, int height, double cellSize,
	const Math::Vector2dd& offset)
	: width_(width), height_(height), cellSize_(cellSize), offset_(offset),
	  values_(static_cast<std::size_t>(width) * height, 0.0)
{
}

Math::Vector2dd StableFluidsGrid2d::samplePosition(int i, int j) const
{
	return (Math::Vector2dd(i, j) + offset_) * cellSize_;
}

Math::Vector2dd StableFluidsGrid2d::gridCoordinates(const Math::Vector2dd& position) const
{
	return position / cellSize_ - offset_;
}

double StableFluidsGrid2d::sample(const Math::Vector2dd& position) const
{
	if (values_.empty() || !isFinite(position)) {
		return 0.0;
	}
	const auto grid = gridCoordinates(position);
	const double x = std::clamp(grid.x, 0.0, static_cast<double>(width_ - 1));
	const double y = std::clamp(grid.y, 0.0, static_cast<double>(height_ - 1));
	const int i = static_cast<int>(x);
	const int j = static_cast<int>(y);
	const int nextI = std::min(i + 1, width_ - 1);
	const int nextJ = std::min(j + 1, height_ - 1);
	const auto row = static_cast<std::size_t>(j) * width_;
	const auto nextRow = static_cast<std::size_t>(nextJ) * width_;
	const double lower = std::lerp(values_[row + i], values_[row + nextI], x - i);
	const double upper = std::lerp(values_[nextRow + i], values_[nextRow + nextI], x - i);
	return std::lerp(lower, upper, y - j);
}

bool StableFluidsSolver::initialize(const StableFluidsSettings& settings)
{
	const int nx = settings.nx;
	const int ny = settings.ny;
	const double h = settings.cellSize;
	const double dt = settings.timeStep;
	if (nx <= 0 || ny <= 0 || nx == std::numeric_limits<int>::max() ||
		ny == std::numeric_limits<int>::max() || !std::isfinite(h) || h <= 0.0 ||
		!std::isfinite(dt) || dt <= 0.0 || !std::isfinite(h * std::max(nx, ny)) || h / 2.0 == 0.0) {
		return false;
	}

	if ((settings.projection != StableFluidsProjection::PreconditionedConjugateGradient &&
		settings.projection != StableFluidsProjection::RedBlackGaussSeidel) ||
		settings.projectionMaxIterations <= 0 ||
		!std::isfinite(settings.projectionRelativeTolerance) || settings.projectionRelativeTolerance < 0.0 ||
		!std::isfinite(settings.projectionAbsoluteTolerance) || settings.projectionAbsoluteTolerance < 0.0) {
		return false;
	}
	const double maxCoefficient = std::numeric_limits<double>::max() / 4.0;
	const auto validDiffusion = [&](double diffusivity) {
		const double coefficient = diffusionCoefficient(diffusivity, settings);
		return std::isfinite(diffusivity) && diffusivity >= 0.0 && coefficient <= maxCoefficient;
	};
	if (!validDiffusion(settings.viscosity) || !validDiffusion(settings.densityDiffusivity) ||
		!std::isfinite(settings.buoyancy) || settings.buoyancy < 0.0 || settings.diffusionIterations <= 0) {
		return false;
	}

	const auto maxSamples = density_.values_.max_size();
	if (static_cast<std::size_t>(nx + 1) > maxSamples / ny ||
		static_cast<std::size_t>(nx) > maxSamples / (ny + 1)) {
		return false;
	}

	StableFluidsGrid2d u(nx + 1, ny, h, {0.0, 0.5});
	StableFluidsGrid2d v(nx, ny + 1, h, {0.5, 0.0});
	StableFluidsGrid2d density(nx, ny, h, {0.5, 0.5});
	StableFluidsGrid2d pressure(nx, ny, h, {0.5, 0.5});
	std::vector<double> rhs(density.values_.size()), correction(density.values_.size());
	std::vector<double> projectedU(u.values_.size()), projectedV(v.values_.size());
	nextU_ = u;
	nextV_ = v;
	nextDensity_ = density;
	nextPressure_ = pressure;
	transportedDensity_.resize(density.values_.size());
	pressureDiagonal_.resize(rhs.size());
	for (int j = 0; j < ny; ++j) {
		const auto row = static_cast<std::size_t>(j) * nx;
		for (int i = 0; i < nx; ++i) {
			pressureDiagonal_[row + i] = (i > 0) + (i + 1 < nx) + (j > 0) + (j + 1 < ny);
		}
	}
	residual_.resize(rhs.size());
	direction_.resize(rhs.size());
	matrixProduct_.resize(rhs.size());
	u_ = std::move(u);
	v_ = std::move(v);
	density_ = std::move(density);
	pressure_ = std::move(pressure);
	rhs_ = std::move(rhs);
	correction_ = std::move(correction);
	projectedU_ = std::move(projectedU);
	projectedV_ = std::move(projectedV);
	settings_ = settings;
	stats_ = {};
	return true;
}

void StableFluidsSolver::reset()
{
	for (auto* grid : {&u_, &v_, &density_, &pressure_}) {
		std::ranges::fill(grid->values_, 0.0);
	}
	stats_ = {};
}

bool StableFluidsSolver::setVelocity(std::span<const double> u, std::span<const double> v)
{
	if (density_.values_.empty() || u.size() != u_.values_.size() || v.size() != v_.values_.size() ||
		!std::ranges::all_of(u, isFiniteScalar) || !std::ranges::all_of(v, isFiniteScalar)) {
		return false;
	}

	std::ranges::copy(u, projectedU_.begin());
	std::ranges::copy(v, projectedV_.begin());
	const int nx = settings_.nx;
	const int ny = settings_.ny;
	for (int j = 0; j < ny; ++j) {
		const auto row = static_cast<std::size_t>(j) * (nx + 1);
		projectedU_[row] = projectedU_[row + nx] = 0.0;
	}
	std::fill_n(projectedV_.begin(), nx, 0.0);
	std::fill_n(projectedV_.end() - nx, nx, 0.0);
	u_.values_.swap(projectedU_);
	v_.values_.swap(projectedV_);
	return true;
}

bool StableFluidsSolver::setDensity(std::span<const double> density)
{
	if (density_.values_.empty() || density.size() != density_.values_.size()) {
		return false;
	}
	std::ranges::copy(density, nextDensity_.values_.begin());
	auto next = stats_;
	if (!measureDensity(nextDensity_, next)) {
		return false;
	}
	density_.values_.swap(nextDensity_.values_);
	stats_ = next;
	return true;
}

bool StableFluidsSolver::projectVelocity()
{
	auto next = stats_;
	next.projectionIterations = 0;
	if (density_.values_.empty() || !project(u_, v_, pressure_, next)) {
		return false;
	}
	stats_ = next;
	return true;
}

bool StableFluidsSolver::step(std::span<const StableFluidsInput> inputs)
{
	return step(inputs, nullptr);
}

bool StableFluidsSolver::step(std::span<const StableFluidsInput> inputs, StableFluidsStepTiming* timing)
{
	if (density_.values_.empty() || stats_.completedSteps == std::numeric_limits<std::uint64_t>::max()) {
		return false;
	}
	for (const auto& input : inputs) {
		if (input.step != stats_.completedSteps || !isFinite(input.center) ||
			!isFinite(input.acceleration) || !std::isfinite(input.radius) || input.radius <= 0.0 ||
			!std::isfinite(input.densityRate) || input.densityRate < 0.0) {
			return false;
		}
	}
	using namespace StableFluidsDetail;
	using Clock = std::chrono::steady_clock;
	const auto beginTiming = [timing] { return timing ? Clock::now() : Clock::time_point{}; };
	const auto elapsedMs = [](Clock::time_point start) {
		return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
	};
	StableFluidsStepTiming measured;
	const double dt = settings_.timeStep;
	const int sweeps = settings_.diffusionIterations;
	nextU_.values_ = u_.values_;
	nextV_.values_ = v_.values_;
	nextDensity_.values_ = density_.values_;
	applyForces(inputs);
	const double viscosity = diffusionCoefficient(settings_.viscosity, settings_);
	if (viscosity > 0.0) {
		const auto start = beginTiming();
		diffuse(nextU_, viscosity, sweeps, WallFaces::X, projectedU_);
		diffuse(nextV_, viscosity, sweeps, WallFaces::Y, projectedV_);
		nextU_.values_.swap(projectedU_);
		nextV_.values_.swap(projectedV_);
		if (timing) measured.diffusionMs += elapsedMs(start);
	}
	StableFluidsStats first;
	StableFluidsStats next;
	auto start = beginTiming();
	if (!project(nextU_, nextV_, nextPressure_, first)) return false;
	if (timing) measured.projectionMs += elapsedMs(start);
	start = beginTiming();
	if (!advect(nextU_, nextU_, nextV_, dt, WallFaces::X, projectedU_, next.maxTraceDistanceCells) ||
		!advect(nextV_, nextU_, nextV_, dt, WallFaces::Y, projectedV_, next.maxTraceDistanceCells)) {
		return false;
	}
	nextU_.values_.swap(projectedU_);
	nextV_.values_.swap(projectedV_);
	if (timing) measured.advectionMs += elapsedMs(start);
	start = beginTiming();
	if (!project(nextU_, nextV_, nextPressure_, next)) {
		return false;
	}
	if (timing) measured.projectionMs += elapsedMs(start);
	next.projectionIterations += first.projectionIterations;
	next.projectionConverged = first.projectionConverged && next.projectionConverged;

	addSmoke(inputs);
	const double diffusivity = diffusionCoefficient(settings_.densityDiffusivity, settings_);
	if (diffusivity > 0.0) {
		start = beginTiming();
		diffuse(nextDensity_, diffusivity, sweeps, WallFaces::None, transportedDensity_);
		nextDensity_.values_.swap(transportedDensity_);
		if (timing) measured.diffusionMs += elapsedMs(start);
	}
	start = beginTiming();
	if (!std::ranges::all_of(nextDensity_.values_, isFiniteScalar) ||
		!advect(nextDensity_, nextU_, nextV_, dt, WallFaces::None, transportedDensity_, next.maxTraceDistanceCells)) {
		return false;
	}
	nextDensity_.values_.swap(transportedDensity_);
	if (timing) measured.advectionMs += elapsedMs(start);
	if (!measureDensity(nextDensity_, next)) {
		return false;
	}

	u_.values_.swap(nextU_.values_);
	v_.values_.swap(nextV_.values_);
	density_.values_.swap(nextDensity_.values_);
	pressure_.values_.swap(nextPressure_.values_);
	next.completedSteps = stats_.completedSteps + 1;
	stats_ = next;
	if (timing) *timing = measured;
	return true;
}

void StableFluidsSolver::applyForces(std::span<const StableFluidsInput> inputs)
{
	for (const auto& input : inputs) {
		addSource(nextU_, input, input.acceleration.x);
		addSource(nextV_, input, input.acceleration.y);
	}
	if (settings_.buoyancy > 0.0) {
		const auto nx = static_cast<std::size_t>(settings_.nx);
		for (int j = 1; j < settings_.ny; ++j) {
			const auto row = static_cast<std::size_t>(j) * nx;
			for (std::size_t i = 0; i < nx; ++i) {
				const auto face = row + i;
				const double smoke = std::midpoint(density_.values_[face - nx], density_.values_[face]);
				nextV_.values_[face] += settings_.timeStep * (settings_.buoyancy * smoke);
			}
		}
	}
}

void StableFluidsSolver::addSmoke(std::span<const StableFluidsInput> inputs)
{
	for (const auto& input : inputs) {
		addSource(nextDensity_, input, input.densityRate);
	}
}

void StableFluidsSolver::addSource(StableFluidsGrid2d& grid, const StableFluidsInput& input, double rate)
{
	if (rate == 0.0) {
		return;
	}
	const int skipX = grid.offset_.x == 0.0;
	const int skipY = grid.offset_.y == 0.0;
	for (int j = skipY; j < grid.height() - skipY; ++j) {
		const auto row = static_cast<std::size_t>(j) * grid.width();
		for (int i = skipX; i < grid.width() - skipX; ++i) {
			const auto offset = (grid.samplePosition(i, j) - input.center) / input.radius;
			const double weight = 1.0 - glm::dot(offset, offset);
			if (weight > 0.0) {
				grid.values_[row + i] += settings_.timeStep * (rate * weight);
			}
		}
	}
}

bool StableFluidsSolver::measureDensity(const StableFluidsGrid2d& density, StableFluidsStats& stats) const
{
	const auto values = density.values();
	double mean = 0.0;
	double min = values.front();
	double max = min;
	for (double value : values) {
		if (!std::isfinite(value) || value < 0.0) {
			return false;
		}
		min = std::min(min, value);
		max = std::max(max, value);
		mean += value / static_cast<double>(values.size());
	}
	const double h = settings_.cellSize;
	stats.totalDensity = (mean * (h * settings_.nx)) * (h * settings_.ny);
	stats.minDensity = min;
	stats.peakDensity = max;
	return std::isfinite(stats.totalDensity);
}

bool StableFluidsSolver::project(StableFluidsGrid2d& u, StableFluidsGrid2d& v,
	StableFluidsGrid2d& pressure, StableFluidsStats& stats)
{
	const int nx = settings_.nx;
	const int ny = settings_.ny;
	const double h = settings_.cellSize;
	const double count = static_cast<double>(rhs_.size());
	auto fluxDifference = [nx](const auto& u, const auto& v, std::size_t row, int i, int j) {
		const auto faceU = row + i + j;
		const auto faceV = row + i;
		return (u[faceU + 1] - u[faceU]) + (v[faceV + nx] - v[faceV]);
	};

	// Solve for q/h with the unit-grid Laplacian. Its RHS is h*Du;
	// differences of q/h give Gq in velocity units.
	double mean = 0.0;
	double beforeSquared = 0.0;
	for (int j = 0; j < ny; ++j) {
		const auto row = static_cast<std::size_t>(j) * nx;
		for (int i = 0; i < nx; ++i) {
			const double flux = fluxDifference(u.values_, v.values_, row, i, j);
			rhs_[row + i] = flux;
			mean += flux / count;
			const double divergence = flux / h;
			beforeSquared += divergence * (divergence / count);
		}
	}
	stats.divergenceRmsBefore = std::sqrt(beforeSquared);
	stats.divergenceMeanBefore = mean / h;
	if (!std::isfinite(stats.divergenceRmsBefore) || !std::isfinite(stats.divergenceMeanBefore)) {
		return false;
	}

	double rhsSquared = 0.0;
	for (double& rhs : rhs_) {
		rhs -= mean;
		const double divergence = rhs / h;
		rhsSquared += divergence * (divergence / count);
	}
	const double rhsRms = std::sqrt(rhsSquared);
	if (!std::isfinite(rhsRms)) {
		return false;
	}

	double residual = rhsRms;
	if (projectionConverged(residual, rhsRms)) {
		std::ranges::fill(pressure.values_, 0.0);
		stats.projectionConverged = true;
		stats.divergenceRmsAfter = stats.divergenceRmsBefore;
		stats.projectionResidualRms = residual;
		stats.projectionRelativeResidual = rhsRms > 0.0 ? 1.0 : 0.0;
		return true;
	}
	std::ranges::fill(correction_, 0.0);

	const bool solved = settings_.projection == StableFluidsProjection::PreconditionedConjugateGradient
		? solvePressurePcg(rhsRms, residual, stats.projectionIterations)
		: solvePressureGaussSeidel(rhsRms, residual, stats.projectionIterations);
	if (!solved) {
		return false;
	}
	stats.projectionConverged = projectionConverged(residual, rhsRms);
	stats.projectionResidualRms = residual;
	stats.projectionRelativeResidual = residual / rhsRms;

	// Apply G to internal faces only. The wall faces already hold zero.
	projectedU_ = u.values_;
	projectedV_ = v.values_;
	double gauge = 0.0;
	for (int j = 0; j < ny; ++j) {
		const auto row = static_cast<std::size_t>(j) * nx;
		for (int i = 0; i < nx; ++i) {
			const auto cell = row + i;
			gauge += correction_[cell] / count;
			if (i > 0) {
				projectedU_[cell + j] -= correction_[cell] - correction_[cell - 1];
			}
			if (j > 0) {
				projectedV_[cell] -= correction_[cell] - correction_[cell - nx];
			}
		}
	}
	double afterSquared = 0.0;
	for (int j = 0; j < ny; ++j) {
		const auto row = static_cast<std::size_t>(j) * nx;
		for (int i = 0; i < nx; ++i) {
			const auto cell = row + i;
			const double divergence = fluxDifference(projectedU_, projectedV_, row, i, j) / h;
			afterSquared += divergence * (divergence / count);
			correction_[cell] = (correction_[cell] - gauge) * h;
			if (!std::isfinite(correction_[cell])) {
				return false;
			}
		}
	}
	stats.divergenceRmsAfter = std::sqrt(afterSquared);
	if (!std::isfinite(stats.divergenceRmsAfter)) {
		return false;
	}
	u.values_.swap(projectedU_);
	v.values_.swap(projectedV_);
	pressure.values_.swap(correction_);
	return true;
}

bool StableFluidsSolver::projectionConverged(double residual, double rhsRms) const
{
	return residual <= settings_.projectionAbsoluteTolerance ||
		residual / rhsRms <= settings_.projectionRelativeTolerance;
}

bool StableFluidsSolver::solvePressureGaussSeidel(double rhsRms, double& residual,
	std::uint64_t& iterations)
{
	const int nx = settings_.nx;
	const int ny = settings_.ny;
	const double h = settings_.cellSize;
	const double count = static_cast<double>(rhs_.size());
	// Across a wall, the pressure equals the adjacent interior value.
	// Omit that neighbor from both the diagonal and the off-diagonal sum.
	auto stencil = [&](std::size_t cell, int i, int j) {
		double sum = 0.0;
		int degree = 0;
		if (i > 0) {
			sum += correction_[cell - 1];
			++degree;
		}
		if (i + 1 < nx) {
			sum += correction_[cell + 1];
			++degree;
		}
		if (j > 0) {
			sum += correction_[cell - nx];
			++degree;
		}
		if (j + 1 < ny) {
			sum += correction_[cell + nx];
			++degree;
		}
		return std::pair{sum, degree};
	};

	const auto maxIterations = static_cast<std::uint64_t>(settings_.projectionMaxIterations);
	while (iterations < maxIterations && !projectionConverged(residual, rhsRms)) {
		for (int color = 0; color < 2; ++color) {
			for (int j = 0; j < ny; ++j) {
				const auto row = static_cast<std::size_t>(j) * nx;
				for (int i = color ^ (j & 1); i < nx; i += 2) {
					const auto cell = row + i;
					const auto [sum, degree] = stencil(cell, i, j);
					correction_[cell] = (sum - rhs_[cell]) / degree;
				}
			}
		}
		++iterations;
		double squared = 0.0;
		for (int j = 0; j < ny; ++j) {
			const auto row = static_cast<std::size_t>(j) * nx;
			for (int i = 0; i < nx; ++i) {
				const auto cell = row + i;
				const auto [sum, degree] = stencil(cell, i, j);
				const double error = (rhs_[cell] - (sum - degree * correction_[cell])) / h;
				squared += error * (error / count);
			}
		}
		residual = std::sqrt(squared);
		if (!std::isfinite(residual)) {
			return false;
		}
	}
	return true;
}

void StableFluidsSolver::applyPressureMatrix(const std::vector<double>& input,
	std::vector<double>& output) const
{
	const int nx = settings_.nx;
	const int ny = settings_.ny;
	for (int j = 0; j < ny; ++j) {
		const auto row = static_cast<std::size_t>(j) * nx;
		for (int i = 0; i < nx; ++i) {
			const auto cell = row + i;
			double value = 0.0;
			if (i > 0) value += input[cell] - input[cell - 1];
			if (i + 1 < nx) value += input[cell] - input[cell + 1];
			if (j > 0) value += input[cell] - input[cell - nx];
			if (j + 1 < ny) value += input[cell] - input[cell + nx];
			output[cell] = value;
		}
	}
}

bool StableFluidsSolver::solvePressurePcg(double rhsRms, double& residual,
	std::uint64_t& iterations)
{
	const int nx = settings_.nx;
	const int ny = settings_.ny;
	const double h = settings_.cellSize;
	const auto count = rhs_.size();
	const auto maxIterations = static_cast<std::uint64_t>(settings_.projectionMaxIterations);
	// Use -DG and normalize the RHS to keep the dot products in range.
	const auto normalizedRhs = [&](std::size_t cell) { return -(rhs_[cell] / h) / rhsRms; };
	for (std::size_t cell = 0; cell < count; ++cell) {
		residual_[cell] = normalizedRhs(cell);
	}
	const auto recomputeResidual = [&] {
		applyPressureMatrix(correction_, matrixProduct_);
		double squared = 0.0;
		for (std::size_t cell = 0; cell < count; ++cell) {
			residual_[cell] = normalizedRhs(cell) - matrixProduct_[cell];
			squared += residual_[cell] * residual_[cell];
		}
		residual = std::sqrt(squared / count) * rhsRms;
	};
	double previousRho = 0.0;
	while (iterations < maxIterations) {
		// Apply the symmetric Gauss?Seidel preconditioner
		// (D + U)^-1 D (D + L)^-1 for the closed-wall Laplacian.
		auto& preconditioned = matrixProduct_;
		for (int j = 0; j < ny; ++j) {
			const auto row = static_cast<std::size_t>(j) * nx;
			for (int i = 0; i < nx; ++i) {
				const auto cell = row + i;
				double value = residual_[cell];
				if (i > 0) value += preconditioned[cell - 1];
				if (j > 0) value += preconditioned[cell - nx];
				preconditioned[cell] = value / pressureDiagonal_[cell];
			}
		}
		double preconditionedSum = 0.0;
		for (int j = ny - 1; j >= 0; --j) {
			const auto row = static_cast<std::size_t>(j) * nx;
			for (int i = nx - 1; i >= 0; --i) {
				const auto cell = row + i;
				double upper = 0.0;
				if (i + 1 < nx) upper += preconditioned[cell + 1];
				if (j + 1 < ny) upper += preconditioned[cell + nx];
				preconditioned[cell] += upper / pressureDiagonal_[cell];
				preconditionedSum += preconditioned[cell];
			}
		}

		// Remove the constant null mode of the Neumann operator.
		const double preconditionedMean = preconditionedSum / count;
		double rho = 0.0;
		for (std::size_t cell = 0; cell < count; ++cell) {
			preconditioned[cell] -= preconditionedMean;
			rho += residual_[cell] * preconditioned[cell];
		}
		if (!std::isfinite(rho)) return false;
		if (rho <= 0.0) {
			recomputeResidual();
			break;
		}
		const double beta = previousRho > 0.0 ? rho / previousRho : 0.0;
		for (std::size_t cell = 0; cell < count; ++cell) {
			direction_[cell] = beta == 0.0 ? preconditioned[cell]
				: preconditioned[cell] + beta * direction_[cell];
		}
		applyPressureMatrix(direction_, matrixProduct_);
		const double curvature = std::inner_product(direction_.begin(), direction_.end(),
			matrixProduct_.begin(), 0.0);
		if (!std::isfinite(curvature)) return false;
		if (curvature <= 0.0) {
			recomputeResidual();
			break;
		}
		const double alpha = rho / curvature;
		double squared = 0.0;
		for (std::size_t cell = 0; cell < count; ++cell) {
			correction_[cell] += alpha * direction_[cell];
			residual_[cell] -= alpha * matrixProduct_[cell];
			squared += residual_[cell] * residual_[cell];
		}
		residual = std::sqrt(squared / count) * rhsRms;
		if (!std::isfinite(residual)) return false;
		++iterations;
		previousRho = rho;

		if (projectionConverged(residual, rhsRms) || iterations == maxIterations) {
			// Recompute the true residual before reporting convergence. If the
			// recurrence drifted, restart from the recomputed residual.
			recomputeResidual();
			if (!std::isfinite(residual)) return false;
			if (projectionConverged(residual, rhsRms)) break;
			previousRho = 0.0;
		}
	}
	for (double& value : correction_) {
		value *= h * rhsRms;
	}
	return std::isfinite(residual);
}

}
