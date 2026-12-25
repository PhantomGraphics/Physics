#include "pch.h"
// Uploads rigid bodies, soft bodies and hair to their renderers.
#include "../FluidApp.h"
#include "Physics/World/Commands/CommandParse.h"
#include <chrono>
#include "../../Core/Cloud/CloudDensity.h"
#include "../../../CGLib/VulkanGraphics/SpvResolver.h"
#include <algorithm>
#include <cmath>
#include "imgui.h"

namespace Phantom {

void FluidApp::syncRigidRenderer()
{
    flameRenderer_.notifySimulationAdvanced(!world_.rigid().isRunning() && !flameWorld_.isRunning());
    auto wd = world_.rigid().buildWireData(rigidGltfRenderer_.mode() != BodyRenderMode::Shaded);
    rigidRenderer_.update(wd.positions, wd.colors, wd.indices,
                           fluidRenderer_.getProjMatrix() * fluidRenderer_.getViewMatrix());
    // Reconcile the shaded (glTF) instances with the current body set -- cheap
    // no-op when nothing changed (preset switch / AddSphere/AddBox/AddFloor all
    // funnel through onRigidWorldChanged -> here).
    rigidGltfRenderer_.syncFromWorld();
}

void FluidApp::syncSoftRenderer()
{
    flameRenderer_.notifySimulationAdvanced(!softWorld_.isRunning());
    auto wd = softWorld_.buildWireData();
    softRenderer_.update(wd.positions, wd.colors, wd.indices,
                          fluidRenderer_.getProjMatrix() * fluidRenderer_.getViewMatrix());
    softGltfRenderer_.syncFromWorld();
}

void FluidApp::syncHairRenderer()
{
    // Invalidate flame PBVR accumulation when another visible domain moves.
    flameRenderer_.notifySimulationAdvanced(!hairWorld_.isRunning());
    const auto wd = hairWorld_.buildWireData();
    hairRenderer_.update(wd.positions, wd.colors, wd.indices,
        fluidRenderer_.getProjMatrix() * fluidRenderer_.getViewMatrix());
}

} // namespace Phantom
