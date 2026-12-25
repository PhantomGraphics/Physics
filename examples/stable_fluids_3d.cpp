#include "Physics/Core/Fluid/StableFluidsSolver3d.h"

#include <algorithm>
#include <fstream>
#include <iostream>

int main(int argc, char** argv)
{
	using namespace Phantom::Physics;
	const char* output = argc > 1 ? argv[1] : "stable_fluids_3d_slice.pgm";
	StableFluidsSettings3d settings;
	settings.buoyancy = 0.5;
	StableFluidsSolver3d solver;
	if (!solver.initialize(settings)) return 1;
	StableFluidsInput3d source{0, {0.5, 0.23, 0.35}, 0.13, 3.0, {0.0, 0.5, 1.0}};
	for (; source.step < 30; ++source.step) {
		if (!solver.step({&source, 1}) || !solver.stats().projectionConverged) {
			std::cerr << "Simulation failed at step " << source.step << '\n';
			return 1;
		}
	}

	// Write the XY plane through the center of the source.
	const auto& density = solver.density();
	const int slice = static_cast<int>(source.center.z / settings.cellSize);
	std::ofstream image(output);
	image << "P2\n" << density.width() << ' ' << density.height() << "\n255\n";
	for (int y = density.height() - 1; y >= 0; --y) {
		for (int x = 0; x < density.width(); ++x) {
			const auto index = (slice * density.height() + y) * density.width() + x;
			const double normalized = density.values()[index] / solver.stats().peakDensity;
			image << static_cast<int>(std::clamp(normalized, 0.0, 1.0) * 255.0) << ' ';
		}
		image << '\n';
	}
	image.close();
	if (!image) {
		std::cerr << "Could not write " << output << '\n';
		return 1;
	}
	std::cout << "steps=" << solver.stats().completedSteps
		<< " total_density=" << solver.stats().totalDensity
		<< " divergence_rms=" << solver.stats().divergenceRmsAfter
		<< " slice=" << output << '\n';
}
