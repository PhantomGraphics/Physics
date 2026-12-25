#include "pch.h"
// Uploads fluid particles, volume, mesh and the SSFR anisotropic kernel.
#include "../FluidApp.h"
#include "Physics/World/Commands/CommandParse.h"
#include <chrono>
#include "../../Core/Cloud/CloudDensity.h"
#include "../../../CGLib/VulkanGraphics/SpvResolver.h"
#include <algorithm>
#include <cmath>
#include "imgui.h"

namespace Phantom {

void FluidApp::syncVolumeRenderer()
{
    const auto voxels = volumeConverter_.getVoxelPositions();

    std::vector<float> positions, colors, sizes;
    positions.reserve(voxels.size() * 3);
    colors.reserve(voxels.size() * 4);
    sizes.reserve(voxels.size());
    for (const auto& p : voxels) {
        positions.push_back(p.x);
        positions.push_back(p.y);
        positions.push_back(p.z);
        colors.push_back(0.3f);
        colors.push_back(0.6f);
        colors.push_back(1.0f);
        colors.push_back(0.8f);
        sizes.push_back(4.0f);
    }

    volumeRenderer_.update(positions, colors, sizes,
                            fluidRenderer_.getProjMatrix() * fluidRenderer_.getViewMatrix());
}

void FluidApp::syncMeshRenderer()
{
    meshRenderer_.update(meshConverter_.getPositions(), meshConverter_.getColors(),
                          meshConverter_.getIndices(),
                          fluidRenderer_.getProjMatrix() * fluidRenderer_.getViewMatrix());
}

void FluidApp::syncParticlesToRenderer()
{
    if (world_.getSimulationType() == FluidWorld::SimulationType::GPU_CSPH) {
        syncGpuCsphBufferToRenderer();
        return;
    }

    const auto fluidPositions = world_.getParticlePositions();
    const auto fluidDensities = world_.getParticleDensities();
    const auto spray = world_.getSprayPositions();
    const auto foam  = world_.getFoamPositions();

    ssfrRenderer_.setParticles(fluidPositions);
    ssfrRenderer_.setSprayParticles(spray);
    ssfrRenderer_.setFoamParticles(foam);
    updateAnisotropicKernel(fluidPositions);

    std::vector<glm::vec3> merged;
    merged.reserve(fluidPositions.size() + spray.size() + foam.size());
    merged.insert(merged.end(), fluidPositions.begin(), fluidPositions.end());
    merged.insert(merged.end(), spray.begin(), spray.end());
    merged.insert(merged.end(), foam.begin(), foam.end());
    std::vector<float> densityDeviations;
    densityDeviations.reserve(merged.size());
    const float restDensity = world_.getActiveRestDensity();
    const float invRestDensity = restDensity > 0.0f ? 1.0f / restDensity : 0.0f;
    for (float density : fluidDensities) {
        densityDeviations.push_back((density - restDensity) * invRestDensity);
    }
    // White-water particles do not carry SPH density; use the neutral value.
    densityDeviations.resize(merged.size(), 0.0f);
    fluidRenderer_.setParticles(merged, densityDeviations);
}

void FluidApp::updateAnisotropicKernel(const std::vector<glm::vec3>& positions)
{
    appliedKernelGeneration_ = ssfrSettings_.kernelGeneration();
    // Keyed on the kernel flag alone (not on SSFR being enabled) so turning
    // SSFR on while paused already finds up-to-date ellipsoids.
    const bool wanted = ssfrRenderer_.getAnisotropicKernel() &&
                        ssfrRenderer_.supportsAnisotropicKernel();
    if (!wanted) {
        ssfrRenderer_.clearParticleEllipsoids();
        return;
    }
    const float radius = world_.params().radius;
    ssfrSettings_.setKernelStats(anisotropyBuilder_.build(positions, radius, ssfrSettings_.kernelSettings(),
                                                       ellipsoidCenters_, ellipsoidAxes_));
    ssfrRenderer_.setParticleEllipsoids(ellipsoidCenters_, ellipsoidAxes_);
}

void FluidApp::syncGpuCsphBufferToRenderer()
{
    if (world_.getSimulationType() != FluidWorld::SimulationType::GPU_CSPH) {
        fluidRenderer_.clearDirectGpuBuffer();
        ssfrRenderer_.clearParticleBuffer();
        return;
    }

    auto* solver = world_.getGpuSolver();
    if (!solver) {
        fluidRenderer_.clearDirectGpuBuffer();
        ssfrRenderer_.clearParticleBuffer();
        return;
    }

    const VkBuffer   posBuf = solver->getPositionBuffer();
    const uint32_t   count  = static_cast<uint32_t>(solver->getNumParticles());

    fluidRenderer_.setDirectGpuBuffer(posBuf, count);

    // GPU_CSPH positions never reach the CPU, so the (CPU) anisotropic kernel
    // cannot run here yet; SSFR falls back to sphere sprites.
    ssfrRenderer_.clearParticleEllipsoids();
    appliedKernelGeneration_ = ssfrSettings_.kernelGeneration();

    if (ssfrSettings_.isEnabled()) {
        ssfrRenderer_.setParticleBuffer(posBuf, count);
    }

    ssfrRenderer_.setSprayParticles({});
    ssfrRenderer_.setFoamParticles({});
}

} // namespace Phantom
