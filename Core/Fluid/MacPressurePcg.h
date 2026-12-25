#pragma once

#include <cmath>

namespace Phantom::Physics::Detail {

// The caller supplies the pressure stencil and its preconditioner. The
// residual is initialized to b - A*x, in the units used by the caller.
template<class Cells, class Values, class Iterations, class Multiply, class Precondition,
         class Measure, class Converged, class Recompute>
bool solveMacPressurePcg(const Cells& cells, Values& solution, Values& residual,
    Values& direction, Values& work, double& error, Iterations& iterations,
    Iterations limit, Multiply multiply, Precondition precondition, Measure measure,
    Converged converged, Recompute recompute)
{
    double previousRho = 0.0;
    while (iterations < limit && !converged(error)) {
        precondition(residual, work);
        double rho = 0.0;
        for (const auto i : cells) rho += residual[i] * work[i];
        if (!std::isfinite(rho)) return false;
        if (rho <= 0.0) {
            error = recompute();
            break;
        }
        const double beta = previousRho > 0.0 ? rho / previousRho : 0.0;
        for (const auto i : cells) {
            direction[i] = beta == 0.0 ? work[i] : work[i] + beta * direction[i];
        }
        multiply(direction, work);
        double curvature = 0.0;
        for (const auto i : cells) curvature += direction[i] * work[i];
        if (!std::isfinite(curvature)) return false;
        if (curvature <= 0.0) {
            error = recompute();
            break;
        }
        const double alpha = rho / curvature;
        double squared = 0.0;
        for (const auto i : cells) {
            solution[i] += alpha * direction[i];
            residual[i] -= alpha * work[i];
            squared += residual[i] * residual[i];
        }
        error = measure(squared);
        if (!std::isfinite(error)) return false;
        ++iterations;
        previousRho = rho;
        if (converged(error) || iterations == limit) {
            // Restart if the true residual exposes recurrence drift.
            error = recompute();
            if (!std::isfinite(error)) return false;
            previousRho = 0.0;
        }
    }
    return std::isfinite(error);
}

}
