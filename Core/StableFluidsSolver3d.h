#pragma once

#include "StableFluidsSolver.h"
#include "CGLib/Math/Core/Vector3d.h"

#include <array>

namespace Phantom::Physics {

struct StableFluidsSettings3d : StableFluidsSettings {
	int nz = 32;
};

/// Spherical source in world coordinates. Rates and step indices use the 2D solver's conventions.
struct StableFluidsInput3d {
	std::uint64_t step = 0;
	Math::Vector3dd center{0.0};
	double radius = 1.0;
	double densityRate = 0.0;
	Math::Vector3dd acceleration{0.0};
};

/// Dense field stored with X varying fastest, then Y, then Z.
class StableFluidsGrid3d {
public:
	int width() const { return size_.x; }
	int height() const { return size_.y; }
	int depth() const { return size_.z; }
	std::span<const double> values() const { return values_; }
	Math::Vector3dd samplePosition(int i, int j, int k) const;
	/// Trilinear sampling with constant extension, or zero for an empty grid or invalid position.
	double sample(const Math::Vector3dd& position) const;

private:
	friend class StableFluidsSolver3d;
	friend class FlipSolver3d;
	StableFluidsGrid3d() = default;
	StableFluidsGrid3d(glm::ivec3 size, double cellSize, Math::Vector3dd offset);

	std::size_t index(const glm::ivec3& cell) const;
	bool isWall(const glm::ivec3& cell) const;

	glm::ivec3 size_{0};
	double cellSize_ = 1.0;
	Math::Vector3dd offset_{0.5};
	std::vector<double> values_;
};

/// CPU smoke solver on a closed, free-slip MAC grid. Buoyancy acts along +Y.
class StableFluidsSolver3d {
public:
	/// Invalid settings preserve the current state.
	bool initialize(const StableFluidsSettings3d& settings);
	void reset();
	/// Copies finite face velocities and clears normal velocities on all six walls.
	bool setVelocity(std::span<const double> u, std::span<const double> v, std::span<const double> w);
	bool setDensity(std::span<const double> density);
	bool projectVelocity();
	/// An exhausted projection budget still advances the step and is reported in stats().
	bool step(std::span<const StableFluidsInput3d> inputs = {});

	const StableFluidsSettings3d& settings() const { return settings_; }
	const StableFluidsStats& stats() const { return stats_; }
	const StableFluidsGrid3d& u() const { return fields_.velocity[0]; }
	const StableFluidsGrid3d& v() const { return fields_.velocity[1]; }
	const StableFluidsGrid3d& w() const { return fields_.velocity[2]; }
	const StableFluidsGrid3d& density() const { return fields_.density; }
	const StableFluidsGrid3d& pressure() const { return fields_.pressure; }

private:
	struct Fields {
		std::array<StableFluidsGrid3d, 3> velocity;
		StableFluidsGrid3d density;
		StableFluidsGrid3d pressure;
	};

	bool project(StableFluidsStats& stats);
	bool measureDensity(const StableFluidsGrid3d& density, StableFluidsStats& stats) const;
	void addSource(StableFluidsGrid3d& field, const StableFluidsInput3d& input, double rate);
	void diffuse(StableFluidsGrid3d& field, double diffusivity);
	bool advect(const StableFluidsGrid3d& field, std::vector<double>& output, double& maxTrace) const;

	StableFluidsSettings3d settings_;
	StableFluidsStats stats_;
	Fields fields_{};
	Fields next_{};
	std::array<std::vector<double>, 3> advectedVelocity_;
	std::vector<double> transported_, rhs_, residual_, direction_, work_;
};

}
