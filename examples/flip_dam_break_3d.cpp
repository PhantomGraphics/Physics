#include "Physics/Core/Fluid/FlipSolver3d.h"

#include <fstream>
#include <iomanip>
#include <iostream>
#include <vector>

int main(int argc, char** argv)
{
    using namespace Phantom::Physics;
    const char* output = argc > 1 ? argv[1] : "flip_dam_break_3d.ply";
    FlipSettings3d settings;
    FlipSolver3d solver;
    if (!solver.initialize(settings)) return 1;
    std::vector<FlipParticle3d> block;
    for (const auto& p : solver.particles()) {
        if (p.position.z < 0.375) block.push_back(p);
    }
    if (!solver.setParticles(block)) return 1;
    for (int step = 0; step < 30; ++step) {
        if (!solver.step()) {
            std::cerr << "Incomplete FLIP step " << step << '\n';
            return 1;
        }
    }

    std::ofstream ply(output);
    ply << "ply\nformat ascii 1.0\nelement vertex " << solver.particles().size()
        << "\nproperty double x\nproperty double y\nproperty double z\nend_header\n";
    ply << std::setprecision(17);
    for (const auto& p : solver.particles()) {
        ply << p.position.x << ' ' << p.position.y << ' ' << p.position.z << '\n';
    }
    ply.close();
    if (!ply) {
        std::cerr << "Could not write " << output << '\n';
        return 1;
    }
    std::cout << "steps=" << solver.stats().completedSteps
        << " particles=" << solver.particles().size()
        << " mass=" << solver.totalMass()
        << " divergence_rms=" << solver.stats().divergenceAfter
        << " point_cloud=" << output << '\n';
}
