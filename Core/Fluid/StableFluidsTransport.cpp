#include "StableFluidsTransport.h"

#include <algorithm>
#include <cmath>

namespace Phantom::Physics::StableFluidsDetail {
namespace {

struct Interior {
	int beginX, endX, beginY, endY;
};

Interior interior(const StableFluidsGrid2d& grid, WallFaces walls)
{
	const int skipX = walls == WallFaces::X;
	const int skipY = walls == WallFaces::Y;
	return {skipX, grid.width() - skipX, skipY, grid.height() - skipY};
}

}

bool advect(const StableFluidsGrid2d& field, const StableFluidsGrid2d& u,
	const StableFluidsGrid2d& v, double dt, WallFaces walls,
	std::span<double> output, double& maxDistanceCells)
{
	const Math::Vector2dd domainMax(u.samplePosition(u.width() - 1, 0).x,
		v.samplePosition(0, v.height() - 1).y);
	const double h = u.samplePosition(1, 0).x;
	const Math::Vector2dd origin(0.0);
	const auto region = interior(field, walls);
	const int width = field.width();
	std::ranges::fill(output, 0.0);

	double maxDistanceSquared = 0.0;
	for (int j = region.beginY; j < region.endY; ++j) {
		const auto row = static_cast<std::size_t>(j) * width;
		for (int i = region.beginX; i < region.endX; ++i) {
			const auto position = field.samplePosition(i, j);
			const auto half = Math::Vector2dd(u.sample(position), v.sample(position)) * (dt * 0.5);
			const auto midpoint = glm::clamp(position - half, origin, domainMax);
			const auto full = Math::Vector2dd(u.sample(midpoint), v.sample(midpoint)) * dt;
			const auto halfCells = half / h;
			const auto fullCells = full / h;
			const double halfSquared = glm::dot(halfCells, halfCells);
			const double fullSquared = glm::dot(fullCells, fullCells);
			if (!std::isfinite(halfSquared) || !std::isfinite(fullSquared)) {
				return false;
			}
			maxDistanceSquared = std::max({maxDistanceSquared, halfSquared, fullSquared});
			const auto departure = glm::clamp(position - full, origin, domainMax);
			output[row + i] = field.sample(departure);
		}
	}
	maxDistanceCells = std::max(maxDistanceCells, std::sqrt(maxDistanceSquared));
	return true;
}

void diffuse(const StableFluidsGrid2d& field, double coefficient, int iterations,
	WallFaces walls, std::span<double> output)
{
	const auto source = field.values();
	std::ranges::copy(source, output.begin());
	const auto region = interior(field, walls);
	const int width = field.width();
	const int height = field.height();
	// Missing neighbors represent zero normal gradient. Present wall-normal
	// faces are fixed at zero and still contribute to the diagonal.
	for (int iteration = 0; iteration < iterations; ++iteration) {
		for (int color = 0; color < 2; ++color) {
			for (int j = region.beginY; j < region.endY; ++j) {
				const auto row = static_cast<std::size_t>(j) * width;
				const int start = region.beginX + (color ^ (j & 1) ^ (region.beginX & 1));
				for (int i = start; i < region.endX; i += 2) {
					const auto cell = row + i;
					const int degree = (i > 0) + (i + 1 < width) + (j > 0) + (j + 1 < height);
					const double diagonal = 1.0 + coefficient * degree;
					const double weight = coefficient / diagonal;
					double value = source[cell] / diagonal;
					if (i > 0) { value += weight * output[cell - 1]; }
					if (i + 1 < width) { value += weight * output[cell + 1]; }
					if (j > 0) { value += weight * output[cell - width]; }
					if (j + 1 < height) { value += weight * output[cell + width]; }
					output[cell] = value;
				}
			}
		}
	}
}

}
