#include "Physics/Core/Fluid/FlipSolver.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <vector>

using namespace Phantom::Physics;

int main()
{
    using Clock = std::chrono::steady_clock;
    std::cout << std::setprecision(17);
    std::cout << "nx,ny,alpha,step,time,particles,mass,center_x,center_y,front_x,kinetic_energy,"
                 "potential_energy,max_speed,divergence_before,divergence_after,residual,"
                 "wall_corrections,occupied_area,substeps,iterations,transfer_ms,projection_ms,"
                 "extrapolation_ms,movement_ms,total_ms\n";
    for (const int ny : {32, 64}) {
        FlipSettings rest;
        rest.nx = 2 * ny;
        rest.ny = ny;
        rest.cellSize = 1.0 / ny;
        FlipSolver stillWater;
        if (!stillWater.initialize(rest, FlipScene::StillWater)) return 1;
        for (int step = 0; step < 300; ++step) {
            if (!stillWater.step()) {
                std::cerr << "Still-water projection failed at row count " << ny << '\n';
                return 1;
            }
        }
        std::cerr << rest.nx << 'x' << ny << " still-water max_speed=" << stillWater.stats().maxSpeed << '\n';
        if (stillWater.stats().maxSpeed > 0.01) return 1;

        for (const double ratio : {0.0, 0.95, 1.0}) {
            FlipSettings settings;
            settings.nx = 2 * ny;
            settings.ny = ny;
            settings.cellSize = 1.0 / ny;
            settings.flipRatio = ratio;
            FlipSolver solver;
            if (!solver.initialize(settings)) return 1;
            const auto count = solver.particles().size();
            const auto mass = solver.totalMass();
            std::vector<double> times;
            for (int step = 1; step <= 300; ++step) {
                FlipTiming timing;
                const auto start = Clock::now();
                if (!solver.step(&timing)) {
                    std::cerr << "FLIP failed at " << ny << ", alpha " << ratio << ", step " << step << '\n';
                    return 1;
                }
                const double total = std::chrono::duration<double, std::milli>(Clock::now() - start).count();
                times.push_back(total);
                const auto& s = solver.stats();
                if (solver.particles().size() != count || solver.totalMass() != mass ||
                    !std::isfinite(s.kineticEnergy) || !std::isfinite(s.potentialEnergy)) return 1;
                for (const auto& p : solver.particles()) {
                    if (!(p.position.x >= 0 && p.position.x < 2 && p.position.y >= 0 && p.position.y < 1)) return 1;
                }
                std::cout << settings.nx << ',' << ny << ',' << ratio << ',' << step << ',' << s.time << ','
                          << count << ',' << mass << ',' << s.center.x << ',' << s.center.y << ',' << s.frontX
                          << ',' << s.kineticEnergy << ',' << s.potentialEnergy << ',' << s.maxSpeed << ','
                          << s.divergenceBefore << ',' << s.divergenceAfter << ',' << s.pressureResidual << ','
                          << s.wallCorrections << ',' << s.occupiedCells * settings.cellSize * settings.cellSize
                          << ',' << s.substeps << ',' << s.pressureIterations << ',' << timing.transferMs
                          << ',' << timing.projectionMs << ',' << timing.extrapolationMs << ',' << timing.movementMs
                          << ',' << total << '\n';
            }
            std::ranges::sort(times);
            std::cerr << settings.nx << 'x' << ny << " alpha=" << ratio
                      << " median_ms=" << (times[149] + times[150]) / 2
                      << " p95_ms=" << times[284] << '\n';
        }
    }
}
