#include "StableFluidsSolver.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace Phantom::Physics {
namespace {

bool isFinite(const Math::Vector2dd& value)
{
	return std::isfinite(value.x) && std::isfinite(value.y);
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
	const auto [nx, ny, h, dt] = settings;
	if (nx <= 0 || ny <= 0 || nx == std::numeric_limits<int>::max() ||
		ny == std::numeric_limits<int>::max() || !std::isfinite(h) || h <= 0.0 ||
		!std::isfinite(dt) || dt <= 0.0 || !std::isfinite(h * std::max(nx, ny)) || h / 2.0 == 0.0) {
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
	u_ = std::move(u);
	v_ = std::move(v);
	density_ = std::move(density);
	pressure_ = std::move(pressure);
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

bool StableFluidsSolver::step(std::span<const StableFluidsInput> inputs)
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
	++stats_.completedSteps;
	return true;
}

}
