#include "StableFluidsSolver3d.h"
#include "MacPressurePcg.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <ranges>
#include <utility>

namespace Phantom::Physics {
namespace {

template<class Function>
void forCells(glm::ivec3 size, Function visit)
{
	std::size_t index = 0;
	for (int z = 0; z < size.z; ++z) {
		for (int y = 0; y < size.y; ++y) {
			for (int x = 0; x < size.x; ++x, ++index) {
				visit(glm::ivec3(x, y, z), index);
			}
		}
	}
}

template<class Function>
void forNeighbors(glm::ivec3 size, glm::ivec3 cell, std::size_t index, Function visit)
{
	const std::array<std::size_t, 3> stride{1, static_cast<std::size_t>(size.x),
		static_cast<std::size_t>(size.x) * size.y};
	for (int axis = 0; axis < 3; ++axis) {
		if (cell[axis] > 0) visit(index - stride[axis]);
		if (cell[axis] + 1 < size[axis]) visit(index + stride[axis]);
	}
}

bool finite(const Math::Vector3dd& value)
{
	return std::isfinite(value.x) && std::isfinite(value.y) && std::isfinite(value.z);
}

bool nonnegative(double value)
{
	return std::isfinite(value) && value >= 0.0;
}

double diffusionCoefficient(double diffusivity, const StableFluidsSettings3d& settings)
{
	if (diffusivity == 0.0) return 0.0;
	return (diffusivity / settings.cellSize) * (settings.timeStep / settings.cellSize);
}

}

StableFluidsGrid3d::StableFluidsGrid3d(glm::ivec3 size, double cellSize, Math::Vector3dd offset)
	: size_(size), cellSize_(cellSize), offset_(offset),
	  values_(static_cast<std::size_t>(size.x) * size.y * size.z)
{
}

std::size_t StableFluidsGrid3d::index(const glm::ivec3& cell) const
{
	return (static_cast<std::size_t>(cell.z) * size_.y + cell.y) * size_.x + cell.x;
}

bool StableFluidsGrid3d::isWall(const glm::ivec3& cell) const
{
	for (int axis = 0; axis < 3; ++axis) {
		if (offset_[axis] == 0.0 && (cell[axis] == 0 || cell[axis] == size_[axis] - 1)) return true;
	}
	return false;
}

Math::Vector3dd StableFluidsGrid3d::samplePosition(int i, int j, int k) const
{
	return (Math::Vector3dd(i, j, k) + offset_) * cellSize_;
}

double StableFluidsGrid3d::sample(const Math::Vector3dd& position) const
{
	if (values_.empty() || !finite(position)) return 0.0;
	const auto positionInCells = glm::clamp(position / cellSize_ - offset_,
		Math::Vector3dd(0.0), Math::Vector3dd(size_ - 1));
	const auto low = glm::ivec3(positionInCells);
	const auto high = glm::min(low + 1, size_ - 1);
	const auto weight = positionInCells - Math::Vector3dd(low);
	const auto row = [&](int y, int z) {
		return std::lerp(values_[index({low.x, y, z})], values_[index({high.x, y, z})], weight.x);
	};
	return std::lerp(std::lerp(row(low.y, low.z), row(high.y, low.z), weight.y),
		std::lerp(row(low.y, high.z), row(high.y, high.z), weight.y), weight.z);
}

bool StableFluidsSolver3d::initialize(const StableFluidsSettings3d& settings)
{
	const glm::ivec3 size(settings.nx, settings.ny, settings.nz);
	const double h = settings.cellSize;
	if (glm::any(glm::lessThanEqual(size, glm::ivec3(0))) ||
		glm::any(glm::equal(size, glm::ivec3(std::numeric_limits<int>::max()))) ||
		!nonnegative(h) || h / 2.0 == 0.0 || !finite(Math::Vector3dd(size) * h) ||
		!nonnegative(settings.timeStep) || settings.timeStep == 0.0 ||
		settings.projectionMaxIterations <= 0 || settings.diffusionIterations <= 0 ||
		(settings.projection != StableFluidsProjection::PreconditionedConjugateGradient &&
		 settings.projection != StableFluidsProjection::RedBlackGaussSeidel) ||
		!nonnegative(settings.projectionAbsoluteTolerance) ||
		!nonnegative(settings.projectionRelativeTolerance) || !nonnegative(settings.buoyancy)) {
		return false;
	}
	for (double diffusivity : {settings.viscosity, settings.densityDiffusivity}) {
		const double coefficient = diffusionCoefficient(diffusivity, settings);
		if (!nonnegative(diffusivity) || !nonnegative(coefficient) ||
			coefficient >= std::numeric_limits<double>::max() / 6.0) return false;
	}
	const auto maxSamples = rhs_.max_size();
	Fields fields{};
	for (int axis = 0; axis < 3; ++axis) {
		auto faceSize = size;
		++faceSize[axis];
		if (static_cast<std::size_t>(faceSize.x) > maxSamples / faceSize.y / faceSize.z) return false;
	}
	for (int axis = 0; axis < 3; ++axis) {
		auto faceSize = size;
		++faceSize[axis];
		Math::Vector3dd offset(0.5);
		offset[axis] = 0.0;
		fields.velocity[axis] = StableFluidsGrid3d(faceSize, h, offset);
		advectedVelocity_[axis].resize(fields.velocity[axis].values_.size());
	}
	fields.density = StableFluidsGrid3d(size, h, Math::Vector3dd(0.5));
	fields.pressure = fields.density;
	const auto count = fields.density.values_.size();
	rhs_.resize(count);
	residual_.resize(count);
	direction_.resize(count);
	work_.resize(count);
	const auto largest = std::ranges::max(advectedVelocity_ | std::views::transform(
		[](const auto& values) { return values.size(); }));
	transported_.resize(largest);
	next_ = fields;
	fields_ = std::move(fields);
	settings_ = settings;
	stats_ = {};
	return true;
}

void StableFluidsSolver3d::reset()
{
	for (auto& field : fields_.velocity) std::ranges::fill(field.values_, 0.0);
	std::ranges::fill(fields_.density.values_, 0.0);
	std::ranges::fill(fields_.pressure.values_, 0.0);
	stats_ = {};
}

bool StableFluidsSolver3d::setVelocity(std::span<const double> u, std::span<const double> v,
	std::span<const double> w)
{
	if (fields_.density.values_.empty()) return false;
	const std::array inputs{u, v, w};
	for (int axis = 0; axis < 3; ++axis) {
		if (inputs[axis].size() != fields_.velocity[axis].values_.size() ||
			!std::ranges::all_of(inputs[axis], [](double value) { return std::isfinite(value); })) return false;
	}
	for (int axis = 0; axis < 3; ++axis) {
		auto& field = next_.velocity[axis];
		forCells(field.size_, [&](glm::ivec3 cell, std::size_t index) {
			field.values_[index] = field.isWall(cell) ? 0.0 : inputs[axis][index];
		});
	}
	fields_.velocity.swap(next_.velocity);
	return true;
}

bool StableFluidsSolver3d::setDensity(std::span<const double> density)
{
	if (density.empty() || density.size() != fields_.density.values_.size()) return false;
	std::ranges::copy(density, next_.density.values_.begin());
	auto stats = stats_;
	if (!measureDensity(next_.density, stats)) return false;
	fields_.density.values_.swap(next_.density.values_);
	stats_ = stats;
	return true;
}

bool StableFluidsSolver3d::measureDensity(const StableFluidsGrid3d& density, StableFluidsStats& stats) const
{
	const auto values = density.values();
	double mean = 0.0;
	double low = values.front();
	double high = low;
	for (double value : values) {
		if (!nonnegative(value)) return false;
		low = std::min(low, value);
		high = std::max(high, value);
		mean += value / static_cast<double>(values.size());
	}
	const auto extent = Math::Vector3dd(density.size_) * settings_.cellSize;
	stats.totalDensity = ((mean * extent.x) * extent.y) * extent.z;
	stats.minDensity = low;
	stats.peakDensity = high;
	return std::isfinite(stats.totalDensity);
}

bool StableFluidsSolver3d::projectVelocity()
{
	if (fields_.density.values_.empty()) return false;
	next_.velocity = fields_.velocity;
	auto stats = stats_;
	if (!project(stats)) return false;
	fields_.velocity.swap(next_.velocity);
	fields_.pressure.values_.swap(next_.pressure.values_);
	stats_ = stats;
	return true;
}

bool StableFluidsSolver3d::project(StableFluidsStats& stats)
{
	const auto size = next_.pressure.size_;
	const double h = settings_.cellSize;
	const double count = static_cast<double>(rhs_.size());
	auto& correction = next_.pressure.values_;
	const auto divergence = [&](glm::ivec3 cell) {
		double flux = 0.0;
		for (int axis = 0; axis < 3; ++axis) {
			const auto& face = next_.velocity[axis];
			auto upper = cell;
			++upper[axis];
			flux += face.values_[face.index(upper)] - face.values_[face.index(cell)];
		}
		return flux / h;
	};
	double mean = 0.0;
	double squared = 0.0;
	forCells(size, [&](glm::ivec3 cell, std::size_t index) {
		const double value = divergence(cell);
		rhs_[index] = value;
		mean += value / count;
		squared += value * (value / count);
	});
	stats.divergenceRmsBefore = std::sqrt(squared);
	stats.divergenceMeanBefore = mean;
	squared = 0.0;
	for (double& value : rhs_) {
		value = mean - value;
		squared += value * (value / count);
	}
	const double rhsRms = std::sqrt(squared);
	if (!std::isfinite(rhsRms) || !std::isfinite(stats.divergenceRmsBefore)) return false;

	// Solve the positive Neumann Laplacian against normalized negative divergence.
	const auto converged = [&](double error) {
		return error <= settings_.projectionAbsoluteTolerance ||
			error / rhsRms <= settings_.projectionRelativeTolerance;
	};
	const auto multiply = [&](const auto& input, auto& output) {
		forCells(size, [&](glm::ivec3 cell, std::size_t index) {
			double value = 0.0;
			forNeighbors(size, cell, index, [&](std::size_t neighbor) {
				value += input[index] - input[neighbor];
			});
			output[index] = value;
		});
	};
	const auto measure = [&](double sum) { return std::sqrt(sum / count) * rhsRms; };
	const auto recompute = [&] {
		multiply(correction, work_);
		double sum = 0.0;
		for (std::size_t index = 0; index < rhs_.size(); ++index) {
			residual_[index] = rhs_[index] - work_[index];
			sum += residual_[index] * residual_[index];
		}
		return measure(sum);
	};
	std::ranges::fill(correction, 0.0);
	double error = rhsRms;
	std::uint64_t iterations = 0;
	const auto limit = static_cast<std::uint64_t>(settings_.projectionMaxIterations);
	if (!converged(error)) {
		for (double& value : rhs_) value /= rhsRms;
		residual_ = rhs_;
		if (settings_.projection == StableFluidsProjection::PreconditionedConjugateGradient) {
			// Jacobi preconditioning projected onto the mean-free subspace.
			const auto precondition = [&](const auto& input, auto& output) {
				double average = 0.0;
				forCells(size, [&](glm::ivec3 cell, std::size_t index) {
					int degree = 0;
					forNeighbors(size, cell, index, [&](std::size_t) { ++degree; });
					output[index] = input[index] / degree;
					average += output[index] / count;
				});
				for (double& value : output) value -= average;
			};
			if (!Detail::solveMacPressurePcg(std::views::iota(std::size_t{0}, rhs_.size()),
				correction, residual_, direction_, work_, error, iterations, limit,
				multiply, precondition, measure, converged, recompute)) return false;
		} else {
			while (iterations < limit && !converged(error)) {
				for (int color = 0; color < 2; ++color) {
					forCells(size, [&](glm::ivec3 cell, std::size_t index) {
						if (((cell.x ^ cell.y ^ cell.z) & 1) != color) return;
						double value = rhs_[index];
						int degree = 0;
						forNeighbors(size, cell, index, [&](std::size_t neighbor) {
							value += correction[neighbor];
							++degree;
						});
						correction[index] = value / degree;
					});
				}
				++iterations;
				error = recompute();
				if (!std::isfinite(error)) return false;
			}
		}

		double gauge = 0.0;
		for (double value : correction) gauge += value / count;
		const double velocityScale = h * rhsRms;
		for (int axis = 0; axis < 3; ++axis) {
			auto& face = next_.velocity[axis];
			forCells(size, [&](glm::ivec3 cell, std::size_t index) {
				if (cell[axis] == 0) return;
				auto lower = cell;
				--lower[axis];
				const double gradient = (correction[index] - correction[next_.pressure.index(lower)]) * velocityScale;
				face.values_[face.index(cell)] -= gradient;
			});
		}
		for (double& value : correction) {
			value = ((value - gauge) * velocityScale) * h;
			if (!std::isfinite(value)) return false;
		}
	}
	squared = 0.0;
	forCells(size, [&](glm::ivec3 cell, std::size_t) {
		const double value = divergence(cell);
		squared += value * (value / count);
	});
	stats.divergenceRmsAfter = std::sqrt(squared);
	stats.projectionIterations = iterations;
	stats.projectionConverged = converged(error);
	stats.projectionResidualRms = error;
	stats.projectionRelativeResidual = rhsRms > 0.0 ? error / rhsRms : 0.0;
	return std::isfinite(stats.divergenceRmsAfter);
}

void StableFluidsSolver3d::addSource(StableFluidsGrid3d& field, const StableFluidsInput3d& input,
	double rate)
{
	if (rate == 0.0) return;
	forCells(field.size_, [&](glm::ivec3 cell, std::size_t index) {
		if (field.isWall(cell)) return;
		const auto offset = (field.samplePosition(cell.x, cell.y, cell.z) - input.center) / input.radius;
		const double weight = 1.0 - glm::dot(offset, offset);
		if (weight > 0.0) field.values_[index] += settings_.timeStep * (rate * weight);
	});
}

void StableFluidsSolver3d::diffuse(StableFluidsGrid3d& field, double diffusivity)
{
	const double coefficient = diffusionCoefficient(diffusivity, settings_);
	if (coefficient == 0.0) return;
	std::ranges::copy(field.values_, transported_.begin());
	// Missing neighbors have zero normal gradient. Wall-normal faces are fixed at zero.
	for (int iteration = 0; iteration < settings_.diffusionIterations; ++iteration) {
		for (int color = 0; color < 2; ++color) {
			forCells(field.size_, [&](glm::ivec3 cell, std::size_t index) {
				if (((cell.x ^ cell.y ^ cell.z) & 1) != color || field.isWall(cell)) return;
				int degree = 0;
				forNeighbors(field.size_, cell, index, [&](std::size_t) { ++degree; });
				const double diagonal = 1.0 + coefficient * degree;
				double value = field.values_[index] / diagonal;
				forNeighbors(field.size_, cell, index, [&](std::size_t neighbor) {
					value += (coefficient / diagonal) * transported_[neighbor];
				});
				transported_[index] = value;
			});
		}
	}
	std::copy_n(transported_.begin(), field.values_.size(), field.values_.begin());
}

bool StableFluidsSolver3d::advect(const StableFluidsGrid3d& field, std::vector<double>& output,
	double& maxTrace) const
{
	const auto domainMax = Math::Vector3dd(next_.density.size_) * settings_.cellSize;
	const Math::Vector3dd origin(0.0);
	const auto velocity = [&](const Math::Vector3dd& point) {
		return Math::Vector3dd(next_.velocity[0].sample(point), next_.velocity[1].sample(point),
			next_.velocity[2].sample(point));
	};
	bool valid = true;
	forCells(field.size_, [&](glm::ivec3 cell, std::size_t index) {
		if (!valid) return;
		if (field.isWall(cell)) {
			output[index] = 0.0;
			return;
		}
		const auto point = field.samplePosition(cell.x, cell.y, cell.z);
		const auto half = velocity(point) * (settings_.timeStep * 0.5);
		const auto midpoint = glm::clamp(point - half, origin, domainMax);
		const auto full = velocity(midpoint) * settings_.timeStep;
		const auto halfCells = half / settings_.cellSize;
		const auto fullCells = full / settings_.cellSize;
		const double distance = std::max(glm::length(halfCells), glm::length(fullCells));
		if (!finite(halfCells) || !finite(fullCells) || !std::isfinite(distance)) {
			valid = false;
			return;
		}
		maxTrace = std::max(maxTrace, distance);
		output[index] = field.sample(glm::clamp(point - full, origin, domainMax));
	});
	return valid;
}

bool StableFluidsSolver3d::step(std::span<const StableFluidsInput3d> inputs)
{
	if (fields_.density.values_.empty() || stats_.completedSteps == std::numeric_limits<std::uint64_t>::max()) {
		return false;
	}
	for (const auto& input : inputs) {
		if (input.step != stats_.completedSteps || !finite(input.center) || !finite(input.acceleration) ||
			!nonnegative(input.radius) || input.radius == 0.0 || !nonnegative(input.densityRate)) return false;
	}
	next_ = fields_;
	for (const auto& input : inputs) {
		for (int axis = 0; axis < 3; ++axis) addSource(next_.velocity[axis], input, input.acceleration[axis]);
		addSource(next_.density, input, input.densityRate);
	}
	if (settings_.buoyancy > 0.0) {
		auto& vertical = next_.velocity[1];
		const auto& smoke = fields_.density;
		forCells(smoke.size_, [&](glm::ivec3 cell, std::size_t index) {
			if (cell.y == 0) return;
			const double density = std::midpoint(smoke.values_[index], smoke.values_[index - smoke.width()]);
			vertical.values_[vertical.index(cell)] += settings_.timeStep * (settings_.buoyancy * density);
		});
	}
	for (auto& field : next_.velocity) diffuse(field, settings_.viscosity);
	StableFluidsStats first;
	StableFluidsStats stats;
	if (!project(first)) return false;
	for (int axis = 0; axis < 3; ++axis) {
		if (!advect(next_.velocity[axis], advectedVelocity_[axis], stats.maxTraceDistanceCells)) return false;
	}
	for (int axis = 0; axis < 3; ++axis) next_.velocity[axis].values_.swap(advectedVelocity_[axis]);
	if (!project(stats)) return false;
	stats.projectionIterations += first.projectionIterations;
	stats.projectionConverged = first.projectionConverged && stats.projectionConverged;

	diffuse(next_.density, settings_.densityDiffusivity);
	if (!std::ranges::all_of(next_.density.values_, nonnegative) ||
		!advect(next_.density, transported_, stats.maxTraceDistanceCells)) return false;
	std::copy_n(transported_.begin(), next_.density.values_.size(), next_.density.values_.begin());
	if (!measureDensity(next_.density, stats)) return false;

	std::swap(fields_, next_);
	stats.completedSteps = stats_.completedSteps + 1;
	stats_ = stats;
	return true;
}

}
