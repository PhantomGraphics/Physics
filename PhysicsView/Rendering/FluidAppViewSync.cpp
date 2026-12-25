#include "pch.h"
// Cameras, shared light and render-domain plan handed to the sub-renderers.
#include "../FluidApp.h"
#include "Physics/World/Commands/CommandParse.h"
#include <chrono>
#include "../../Core/Cloud/CloudDensity.h"
#include "../../../CGLib/VulkanGraphics/SpvResolver.h"
#include <algorithm>
#include <cmath>
#include "imgui.h"

namespace Phantom {

void FluidApp::refreshShadowLightVP()
{
    // Frame the shared directional light on a point between the origin (where
    // every physics preset sits) and the shared camera target (20,20,20) with a
    // large ortho extent so both are covered. Kept consistent between the depth
    // render (renderShadowCasters) and the PBR sampling by routing both through
    // ShadowMapPass::getLightVP().
    const glm::vec3 dir = glm::normalize(renderBackground_.lightDirection());
    const glm::vec3 up  = (std::abs(dir.y) > 0.95f) ? glm::vec3(0.f, 0.f, 1.f)
                                                    : glm::vec3(0.f, 1.f, 0.f);
    const glm::vec3 center(12.f, 10.f, 12.f);
    const glm::mat4 view = glm::lookAt(center - dir * 100.f, center, up);
    glm::mat4 proj = glm::ortho(-55.f, 55.f, -55.f, 55.f, 0.1f, 260.f);
    proj[1][1] *= -1.f; // Vulkan Y flip (GLM_FORCE_DEPTH_ZERO_TO_ONE)
    shadowPass_.setLightViewProj(view, proj);

    const glm::mat4 vp = shadowPass_.getLightVP();
    bgGltfRenderer_.setShadowLightVP(vp);
    rigidGltfRenderer_.setShadowLightVP(vp);
    softGltfRenderer_.setShadowLightVP(vp);
}

void FluidApp::syncBackgroundCamera()
{
    // Eye is the translation column of inverse(view) (FluidStudio Phase 1's
    // technique) -- FluidRenderer exposes no eye getter.
    const glm::mat4 view = fluidRenderer_.getViewMatrix();
    const glm::mat4 proj = fluidRenderer_.getProjMatrix();
    const glm::vec3 eye  = glm::vec3(glm::inverse(view)[3]);
    bgGltfRenderer_.setCamera(view, proj, eye);
}

RenderDomainInputs FluidApp::renderDomainInputs(bool useSSFR, bool cloudActive, bool flameInScene) const
{
    RenderDomainInputs in;
    in.useSSFR = useSSFR;
    in.cloudPageActive = cloudActive;
    in.cloudVolumeMode = cloudWorld_.render().volumeMode;
    in.flameInScene = flameInScene;
    in.flameFixedCarriers = flameWorld_.fluid().fixedCarriers;
    in.rigidMode = rigidGltfRenderer_.mode();
    in.softMode = softGltfRenderer_.mode();
    return in;
}

void FluidApp::applyRenderDomains(const RenderDomainPlan& plan)
{
    ssfrRenderer_.setEnabled(plan.ssfr);
    fluidRenderer_.setEnabled(plan.fluidPoints);
    flameRenderer_.setEnabled(plan.flame);
    flameDebugRenderer_.setEnabled(plan.flameDebug);
    cloudVolumeRenderer_.setEnabled(plan.cloudVolume);
    hairRenderer_.setEnabled(plan.hair);
    rigidRenderer_.setEnabled(plan.rigidWire || (plan.rigidShaded && world_.rigid().jointsVisible()
        && !world_.rigid().getWorld().getJoints().empty()));
    rigidGltfRenderer_.setEnabled(plan.rigidShaded);
    softRenderer_.setEnabled(plan.softWire);
    softGltfRenderer_.setEnabled(plan.softShaded);
    bgGltfRenderer_.setVisible(plan.background);
}

void FluidApp::syncSceneCameras()
{
    const glm::mat4 view = fluidRenderer_.getViewMatrix();
    const glm::mat4 proj = fluidRenderer_.getProjMatrix();
    const glm::mat4 viewProj = proj * view;

    ssfrRenderer_.setCamera(proj, view);
    rigidRenderer_.setMVP(viewProj);
    flameDebugRenderer_.setMVP(viewProj);
    softRenderer_.setMVP(viewProj);
    hairRenderer_.setMVP(viewProj);
    volumeRenderer_.setMVP(viewProj);
    meshRenderer_.setMVP(viewProj);

    // The glTF background and shaded bodies compose with the fluid through the same view/proj
    // and the shared directional light. Runs before the base onUpdate() drives their
    // sub-renderer onUpdate().
    syncBackgroundCamera();
    const glm::vec3 eye  = glm::vec3(glm::inverse(view)[3]);
    const glm::vec3 ld   = renderBackground_.lightDirection();
    const glm::vec4 lightDir(glm::normalize(ld), 0.0f);
    const glm::vec4 lightCol(renderBackground_.lightColor(), renderBackground_.lightIntensity());
    rigidGltfRenderer_.setCamera(view, proj, eye);
    combustibleRenderer_.setCamera(view, proj, eye);
    combustibleRenderer_.setLight(lightDir, lightCol);
    rigidGltfRenderer_.setLight(lightDir, lightCol);
    softGltfRenderer_.setCamera(view, proj, eye);
    softGltfRenderer_.setLight(lightDir, lightCol);
}

} // namespace Phantom
