#pragma once

#include "CGLib/Math/Core/Vector2d.h"

#include <cstdint>
#include <span>
#include <vector>

namespace Phantom::Physics {

struct StableFluidsSettings {
	int nx = 32;
	int ny = 32;
	double cellSize = 1.0 / 32.0; ///< Square cell width [m].
	double timeStep = 1.0 / 60.0; ///< Fixed step [s].
	int projectionMaxIterations = 8000;
	double projectionRelativeTolerance = 1e-3;
	double projectionAbsoluteTolerance = 1e-9; ///< Divergence RMS [1/s].
};

/// Source record. Step indices start at zero and reset with the solver.
struct StableFluidsInput {
	std::uint64_t step = 0;
	Math::Vector2dd center{0.0}; ///< World coordinates [m].
	double radius = 1.0; ///< [m]
	double densityRate = 0.0; ///< Smoke concentration per second.
	Math::Vector2dd acceleration{0.0}; ///< [m/s^2]
};

struct StableFluidsStats {
	std::uint64_t completedSteps = 0;
	int projectionIterations = 0;
	bool projectionConverged = true;
	double divergenceRmsBefore = 0.0; ///< [1/s]
	double divergenceRmsAfter = 0.0; ///< [1/s]
	double divergenceMeanBefore = 0.0; ///< Neumann compatibility correction [1/s].
	double projectionResidualRms = 0.0; ///< RMS relative to the mean-free RHS [1/s].
	double projectionRelativeResidual = 0.0;
};

/// Dense row-major field with an independent sample origin for each MAC component.
class StableFluidsGrid2d {
public:
	int width() const { return width_; }
	int height() const { return height_; }
	Math::Vector2dd samplePosition(int i, int j) const;
	Math::Vector2dd gridCoordinates(const Math::Vector2dd& position) const;
	std::span<const double> values() const { return values_; }
	/// Bilinear sampling with constant extension of the outermost samples.
	/// Returns zero for an empty grid or a non-finite position.
	double sample(const Math::Vector2dd& position) const;

private:
	friend class StableFluidsSolver;
	StableFluidsGrid2d() = default;
	StableFluidsGrid2d(int width, int height, double cellSize, const Math::Vector2dd& offset);

	int width_ = 0;
	int height_ = 0;
	double cellSize_ = 1.0;
	Math::Vector2dd offset_{0.0}; ///< Sample offset from the domain origin, in cells.
	std::vector<double> values_;
};

/// Closed, free-slip MAC grid on [0, nx*h] x [0, ny*h]. Face samples at
/// walls hold zero normal velocity. Tangential velocity and smoke extend
/// constantly in the wall-normal direction up to the wall.
class StableFluidsSolver {
public:
	/// Returns false on invalid settings, preserving the current state.
	bool initialize(const StableFluidsSettings& settings);
	void reset();
	/// Copies finite row-major velocities [m/s] and sets wall-normal faces to zero.
	bool setVelocity(std::span<const double> u, std::span<const double> v);
	/// Validates replay records, projects velocity, and advances the clock.
	/// An exhausted iteration budget still advances the step and is reported in stats().
	/// Source application is added with advection and diffusion in Phase 2.
	bool step(std::span<const StableFluidsInput> inputs = {});

	const StableFluidsSettings& settings() const { return settings_; }
	const StableFluidsStats& stats() const { return stats_; }
	const StableFluidsGrid2d& u() const { return u_; } ///< Horizontal velocity [m/s].
	const StableFluidsGrid2d& v() const { return v_; } ///< Vertical velocity [m/s].
	const StableFluidsGrid2d& density() const { return density_; } ///< Dimensionless.
	const StableFluidsGrid2d& pressure() const { return pressure_; } ///< Mean-free q = dt*p/rho [m^2/s].

private:
	bool project(StableFluidsStats& stats);

	StableFluidsSettings settings_;
	StableFluidsStats stats_;
	StableFluidsGrid2d u_, v_, density_, pressure_;
	std::vector<double> rhs_, correction_, projectedU_, projectedV_;
};

}
