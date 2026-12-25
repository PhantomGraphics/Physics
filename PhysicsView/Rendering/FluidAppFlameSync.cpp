#include "pch.h"
// Uploads the flame world (PBVR points, wire debug view, combustibles).
#include "../FluidApp.h"
#include "Physics/World/Commands/CommandParse.h"
#include <chrono>
#include "../../Core/Cloud/CloudDensity.h"
#include "../../../CGLib/VulkanGraphics/SpvResolver.h"
#include <algorithm>
#include <cmath>
#include "imgui.h"

namespace Phantom {

void FluidApp::syncFlameRenderer()
{
    // Maps the flame's particles onto FlameRenderer's two streams (plan
    // Phases 3-4), through the display transform (render().renderScale /
    // renderOffset) that puts the native ~3-unit plume into PhysicsView's
    // shared FluidRenderer camera space. The SPH state itself is untouched.
    //   emitters  = every SPH particle + sparks (blackbody radiance by temperature;
    //               cold ones contribute ~nothing, see FlameBlackbody::relativeRadiance)
    //   absorbers = smoke puffs (optical density = fade envelope * inherited soot)
    // Both render modes consume the same streams.
    const auto& fluid       = flameWorld_.fluid();
    const auto& render      = flameWorld_.render();
    const auto& particles   = fluid.getParticles();
    const auto& secondaries = fluid.getSecondaryParticles();

    const auto& sphere = flameWorld_.solver().getBoundarySphere();
    const auto& cylinder = flameWorld_.solver().getBoundaryCylinder();
    if ((sphere || cylinder) && fluid.fixedCarriers && !flameWasSpherical_) {
        const auto center=sphere?sphere->getCenter():cylinder->getCenter();
        const float extent=sphere?sphere->getRadius():std::max(cylinder->getRadius(),cylinder->getHalfHeight());
        fluidRenderer_.setCameraTarget(glm::vec3(center)*render.renderScale+render.renderOffset);
        fluidRenderer_.setCameraOrbit(extent*render.renderScale*3.3f,1.1f,1.35f);
    }
    flameWasSpherical_=(sphere.has_value() || cylinder.has_value()) && fluid.fixedCarriers;

    const bool coupled=!flameWorld_.bodies().empty();
    if(coupled && !flameWasCoupled_) {
        glm::vec3 center(0);
        for(const auto& b:flameWorld_.bodies()) center+=flameWorld_.physicalTransform().toScene(b->center());
        center/=static_cast<float>(flameWorld_.bodies().size());
        fluidRenderer_.setCameraTarget(center);
        fluidRenderer_.setCameraOrbit(18,1.1f,1.35f);
    }
    flameWasCoupled_=coupled;
    const float     scale  = coupled?flameWorld_.physicalTransform().scale:render.renderScale;
    const glm::vec3 offset = coupled?flameWorld_.physicalTransform().offset:render.renderOffset;
    const auto xf = [&](const Phantom::Math::Vector3df& p) {
        return glm::vec3(p.x, p.y, p.z) * scale + offset;
    };
    const float flameSize = render.particleSize * scale;
    const float smokeSize = render.smokeParticleSize * scale;

    if (fluid.fixedCarriers && (sphere || cylinder)) {
        std::vector<float> points, colors; std::vector<uint32_t> indices;
        const auto line = [&](glm::vec3 a,glm::vec3 b,glm::vec3 color) {
            const uint32_t index=static_cast<uint32_t>(points.size()/3);
            for (auto p : {a,b}) { points.insert(points.end(),{p.x,p.y,p.z}); colors.insert(colors.end(),{color.x,color.y,color.z,1.0f}); }
            indices.insert(indices.end(),{index,index+1});
        };
        if (render.sphereWire && sphere) for(int axis=0;axis<3;++axis) for(int j=0;j<96;++j) {
            const float a=j*6.2831853f/96, b=(j+1)*6.2831853f/96;
            glm::vec3 p(0),q(0); p[(axis+1)%3]=std::cos(a); p[(axis+2)%3]=std::sin(a);
            q[(axis+1)%3]=std::cos(b); q[(axis+2)%3]=std::sin(b);
            line(xf(sphere->getCenter()+p*sphere->getRadius()),xf(sphere->getCenter()+q*sphere->getRadius()),{0.2f,0.5f,0.7f});
        }
        if (render.sphereWire && cylinder) {
            const auto center=cylinder->getCenter(); const float r=cylinder->getRadius(),h=cylinder->getHalfHeight();
            for(float y:{-h,h}) for(int j=0;j<96;++j) {
                const float a=j*6.2831853f/96,b=(j+1)*6.2831853f/96;
                line(xf(center+glm::vec3(r*std::cos(a),y,r*std::sin(a))),
                     xf(center+glm::vec3(r*std::cos(b),y,r*std::sin(b))),{0.2f,0.5f,0.7f});
            }
            for(int j=0;j<4;++j) {
                const float a=j*6.2831853f/4;
                line(xf(center+glm::vec3(r*std::cos(a),-h,r*std::sin(a))),
                     xf(center+glm::vec3(r*std::cos(a),h,r*std::sin(a))),{0.2f,0.5f,0.7f});
            }
        }
        if(render.carrierDebug) for(size_t i=0;i<particles.size();i+=render.carrierDebug==2?4:1) {
            const auto p=xf(particles.positions[i]);
            const float t=std::clamp((particles.temperatures[i]-fluid.getAmbientTemperature())/1000,0.0f,1.0f);
            const glm::vec3 color(t,0.2f,1-t);
            const auto delta=render.carrierDebug==2?glm::vec3(particles.velocities[i])*scale*0.1f:glm::vec3(0,scale*0.01f,0);
            line(p,p+delta,color);
        }
        flameDebugRenderer_.update(points,colors,indices,fluidRenderer_.getProjMatrix()*fluidRenderer_.getViewMatrix());
    }

    std::vector<float> positions, temperatures, sizes;
    positions.reserve((particles.size() + secondaries.size()) * 3);
    temperatures.reserve(particles.size() + secondaries.size());
    sizes.reserve(particles.size() + secondaries.size());
    std::vector<float> smokePositions, smokeDensities, smokeSizes, smokeTemperatures;

    const auto pushEmitter = [&](const glm::vec3& p, float t, float s) {
        positions.push_back(p.x);
        positions.push_back(p.y);
        positions.push_back(p.z);
        temperatures.push_back(t);
        sizes.push_back(s);
    };

    float maxT = fluid.getAmbientTemperature();
    for (size_t i = 0; i < particles.size(); ++i) {
        const float t = particles.temperatures[i];
        if (!std::isfinite(t)) continue;
        maxT = std::max(maxT, t);
        if (!fluid.fixedCarriers || render.carrierDebug==0) pushEmitter(xf(particles.positions[i]), t, flameSize);
    }
    size_t emissionSamples=1;
    const auto& history=flameWorld_.emissionHistory();
    if (fluid.fixedCarriers && render.carrierDebug==0 && !render.pbvrMode && render.temporalBlurFrames>1 && !history.empty()) {
        emissionSamples=std::min(history.size(),static_cast<size_t>(render.temporalBlurFrames));
        // Current primaries were emitted above. Exclude the newest snapshot
        // so the latest state is counted exactly once.
        for(size_t frame=history.size()-emissionSamples;frame+1<history.size();++frame)
            for(size_t i=0;i<history[frame].positions.size();++i) {
                const float t=history[frame].temperatures[i];
                if(std::isfinite(t)) pushEmitter(xf(history[frame].positions[i]),t,flameSize);
            }
    }
    for (const auto& sp : secondaries) {
        if (sp.kind == Phantom::Physics::FlameFluid::SecondaryKind::Spark) {
            // Sparks have no SPH history. Replication cancels the common
            // shutter normalization without changing their appearance.
            for(size_t sample=0;sample<emissionSamples;++sample)
                pushEmitter(xf(sp.position), sp.temperature, flameSize * sp.size);
        } else {
            const glm::vec3 p = xf(sp.position);
            smokePositions.push_back(p.x);
            smokePositions.push_back(p.y);
            smokePositions.push_back(p.z);
            // sp.opacity is the 0..0.5 fade envelope (see updateSecondaryParticles()).
            smokeDensities.push_back(std::max(0.0f, 2.0f * sp.opacity * sp.soot * render.smokeOpacityScale));
            smokeSizes.push_back(smokeSize * sp.size);
            smokeTemperatures.push_back(sp.temperature);
        }
    }

    // Radiance reference temperature. Auto mode follows the hottest particle
    // with a frame EMA -- updated only while the sim advances, so a paused
    // frame keeps identical shading (the PBVR history would otherwise reset
    // every frame and never converge).
    const float simTime = flameWorld_.getSimTime();
    const bool animating = (simTime != flameLastSimTime_);
    // More than ~one step at once (FlameStep:N, FlameReset) is a jump, not motion.
    const bool jumped = std::abs(simTime - flameLastSimTime_) > 1.5f * flameWorld_.getTimeStep();
    if (simTime < flameLastSimTime_) {
        flameAutoRefT_ = render.referenceTemperature; // FlameReset
    }
    if (animating) {
        // Smooth frame-to-frame flicker; after a multi-step jump there is no
        // history worth keeping, so snap straight to the new values.
        const float k = jumped ? 1.0f : 0.1f;
        flameAutoRefT_ += k * (maxT - flameAutoRefT_);
    }
    flameLastSimTime_ = simTime;

    FlameRenderer::Shading shading;
    shading.ambientTemperature = fluid.getAmbientTemperature();
    shading.referenceTemperature = std::max(
        render.autoReferenceTemperature ? flameAutoRefT_ : render.referenceTemperature,
        shading.ambientTemperature + 200.0f);
    shading.exposure = render.exposure;
    shading.emissionWeight = 1.0f/static_cast<float>(emissionSamples);
    shading.whiteBalanceTemperature =
        // Auto adapts to the smoothed hottest temperature (the radiance
        // reference). Tried: the radiance-weighted mean temperature ("gray
        // world" on the emitted light) -- at ~1000-1200 K it is so far from
        // D65 that Bradford extrapolation + gamut clipping turned the halo
        // magenta. The same happens, milder, for any white much below
        // ~2000 K: von Kries/Bradford adaptation is validated down to about
        // incandescent illuminants, and extrapolating along the curved
        // Planckian locus beyond that tints the halo pink -- so clamp.
        render.whiteBalance == 1 ? std::max(shading.referenceTemperature, 2000.0f) :
        render.whiteBalance == 2 ? std::max(render.whiteBalanceTemperature, 500.0f) : 0.0f;
    shading.whiteBalanceDegree = std::clamp(render.whiteBalanceDegree, 0.0f, 1.0f);
    shading.smokeExtinction = render.smokeExtinction;
    shading.smokeDensityProfile = render.smokeDensityProfile;
    shading.smokeGlow = render.smokeGlow;
    shading.smokeAlbedo = glm::vec3(render.smokeAlbedo);
    shading.smokeShadowStrength = render.smokeShadowStrength;
    shading.smokeShadowAmbient = render.smokeShadowAmbient;
    shading.smokeFlameLight = render.smokeFlameLight;
    shading.objectFlameLight = render.objectFlameLight;
    shading.smokeLightDirection = renderBackground_.lightDirection();
    shading.smokeLightRadiance = renderBackground_.lightColor() * renderBackground_.lightIntensity();
    shading.pbvrSubdivision = render.pbvrSubdivision;
    shading.pbvrMinSubPixels = render.pbvrMinSubPixels;
    shading.pbvrDensityScale = render.pbvrDensityScale;

    auto& pbvr = flameRenderer_.pbvrSettings();
    pbvr.lodMode = render.pbvrAdaptive ? FlamePBVRPass::LodMode::Adaptive : FlamePBVRPass::LodMode::Manual;
    pbvr.ensemblesPerFrame = static_cast<uint32_t>(std::clamp(render.pbvrEnsembles, 1, 8));
    pbvr.targetEnsembles = static_cast<uint32_t>(std::max(1, render.pbvrTargetEnsembles));
    pbvr.temporalFrames = render.pbvrTemporalFrames;
    pbvr.budgetMs = render.pbvrBudgetMs;

    flameRenderer_.setEmitters(std::move(positions), std::move(temperatures), std::move(sizes));
    flameRenderer_.setAbsorbers(std::move(smokePositions), std::move(smokeDensities), std::move(smokeSizes),
                                std::move(smokeTemperatures));
    const auto ext = getExtent();
    flameRenderer_.setViewportHeight(ext.height > 0 ? static_cast<float>(ext.height) : 720.0f);
    flameRenderer_.setShading(shading);
    FlameHazePass::Settings haze;
    haze.enabled   = render.hazeEnabled;
    haze.strength  = render.hazeStrength;
    haze.extent    = render.hazeExtent;
    haze.frequency = render.hazeFrequency;
    haze.riseSpeed = render.hazeRiseSpeed;
    flameRenderer_.setHaze(haze, simTime);
    if (animating) flameRenderer_.notifySimulationAdvanced(jumped);
    flameRenderer_.setRenderMode(render.pbvrMode ? FlameRenderer::RenderMode::PBVR
                                                 : FlameRenderer::RenderMode::Normal);
    flameRenderer_.setCamera(fluidRenderer_.getProjMatrix(), fluidRenderer_.getViewMatrix());
}

} // namespace Phantom
