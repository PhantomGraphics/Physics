#include "pch.h"
// Uploads the cloud world (particles and reconstructed density).
#include "../FluidApp.h"
#include "Physics/World/Commands/CommandParse.h"
#include <chrono>
#include "../../Core/Cloud/CloudDensity.h"
#include "../../../CGLib/VulkanGraphics/SpvResolver.h"
#include <algorithm>
#include <cmath>
#include "imgui.h"

namespace Phantom {

void FluidApp::syncCloudRenderer()
{
    // Maps the cloud's z-up metres onto the shared FluidRenderer camera space
    // (y-up, ~40 units across): (x, y, z) m -> (x, z, y) * 0.04. Colour value =
    // cloud water in g/kg (0 = clear air stays neutral).
    const auto& soa = cloudWorld_.particles();
    const auto& dom = cloudWorld_.config().solver;
    const auto& rp = cloudWorld_.render();
    if (rp.volumeMode) {
        // Density grid (rebuilt when the sim advanced or a command changed the scene) + per-frame camera.
        if (cloudDirty_ || cloudSyncedStep_ != cloudWorld_.stepCount()) {
            cloudDirty_ = false;
            cloudSyncedStep_ = cloudWorld_.stepCount();
            const auto desc = Physics::CloudDensity::makeGridDesc(dom.domainMin, dom.domainMax, rp.gridResolution);
            Physics::CloudDensity::reconstruct(soa, desc, rp.supportScale * dom.spacing, cloudDensity_);
            cloudVolumeRenderer_.setDensity(cloudDensity_);
        }
        Volume::ScatteringParams sp;
        sp.extinction = static_cast<float>(rp.extinction);
        sp.albedo = static_cast<float>(rp.albedo);
        sp.phaseG = static_cast<float>(rp.phaseG);
        sp.sunDirection = rp.sunDirection();
        sp.sunIrradiance = static_cast<float>(rp.sunIrradiance);
        sp.ambient = static_cast<float>(rp.ambient);
        sp.stepLength = static_cast<float>(rp.stepScale) * cloudDensity_.desc().cellSize;
        sp.maxSteps = rp.maxSteps;
        cloudVolumeRenderer_.setScattering(sp);
        // cloud (x, y, z) m -> scene (x, z, y) * k, k = 40 / longest domain axis.
        const float k = 40.0f / static_cast<float>(std::max({ dom.domainMax.x, dom.domainMax.y, dom.domainMax.z }));
        const glm::mat4 cloudToScene(glm::vec4(k, 0, 0, 0), glm::vec4(0, 0, k, 0), glm::vec4(0, k, 0, 0), glm::vec4(0, 0, 0, 1));
        cloudVolumeRenderer_.setMode(rp.renderer == 1 ? CloudVolumeRenderer::Mode::Pbvr : CloudVolumeRenderer::Mode::Raymarch);
        {
            auto ps = cloudVolumeRenderer_.pbvrSettings();
            ps.ensemblesPerFrame = static_cast<uint32_t>(std::max(1, rp.pbvrEnsemblesPerFrame));
            ps.targetEnsembles = static_cast<uint32_t>(std::max(1, rp.pbvrTargetEnsembles));
            cloudVolumeRenderer_.setPbvrSettings(ps);
        }
        cloudVolumeRenderer_.setCamera(fluidRenderer_.getProjMatrix(), fluidRenderer_.getViewMatrix(), cloudToScene,
                                       hdrScene_.getExtent().height);
        return;
    }
    if (!cloudDirty_ && cloudSyncedStep_ == cloudWorld_.stepCount()) return;
    cloudDirty_ = false;
    cloudSyncedStep_ = cloudWorld_.stepCount();
    const float scale = 40.0f / static_cast<float>(std::max({ dom.domainMax.x, dom.domainMax.y, dom.domainMax.z }));
    std::vector<glm::vec3> pts(soa.size());
    std::vector<float> qc(soa.size());
    for (size_t i = 0; i < soa.size(); ++i) {
        const auto& p = soa.positions[i];
        pts[i] = glm::vec3(static_cast<float>(p.x), static_cast<float>(p.z), static_cast<float>(p.y)) * scale;
        qc[i] = static_cast<float>(soa.qc[i] * 1000.0);
    }
    fluidRenderer_.setParticles(pts, qc);
}

} // namespace Phantom
