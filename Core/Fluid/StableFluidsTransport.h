#pragma once

#include "StableFluidsSolver.h"

namespace Phantom::Physics::StableFluidsDetail {

enum class WallFaces { None, X, Y };

// The output must be a separate buffer of the same size as the input field.
bool advect(const StableFluidsGrid2d& field, const StableFluidsGrid2d& u,
	const StableFluidsGrid2d& v, double dt, WallFaces walls,
	std::span<double> output, double& maxDistanceCells);

// Backward Euler with in-place red-black sweeps over the output buffer.
// coefficient is dt * diffusivity / h^2. The input field is the fixed RHS.
void diffuse(const StableFluidsGrid2d& field, double coefficient, int iterations,
	WallFaces walls, std::span<double> output);

}
