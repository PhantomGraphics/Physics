#pragma once
#include "HairStrands.h"
#include <span>

namespace Phantom::Physics {

// Camera and particles must use the same coordinate space. Orthographic direction
// points from the hair toward the camera; perspective uses position per particle.
struct HairRibbonView {
    Math::Vector3df position{0.f, 0.f, 5.f};
    Math::Vector3df direction{0.f, 0.f, 1.f};
    bool orthographic = false;
};
struct HairRibbonParams {
    float width = 0.01f; // full root width in particle-space units
    float tipWidthRatio = 0.1f; // [0,1], interpolated by arc length
    bool doubleSided = true; // duplicated vertices with opposite normals/winding
};
struct HairRibbonVertex {
    Math::Vector3df position{0.f};
    Math::Vector3df normal{0.f};
    float u = 0.f, v = 0.f; // across width, then normalized strand arc length
};
struct HairRibbonMesh {
    std::vector<HairRibbonVertex> vertices;
    std::vector<uint32_t> indices; // triangle list
};

// Render-only geometry, independent of simulation density and Vulkan. Offsets must
// partition particles: first 0, last particles.size(), at least two points per
// strand. Thus guide ranges or uniformly sampled HairFollowers can both be used.
// Rebuild after camera/particle changes; input is never modified. Empty input
// with offsets={0} clears the mesh. Invalid/non-finite input preserves output.
// Up to 1,000,000 particles. Completely collapsed strands use a stable fallback.
bool generateHairRibbon(HairRibbonMesh& output,
                        std::span<const Math::Vector3df> particles,
                        std::span<const size_t> offsets,
                        const HairRibbonView& view,
                        const HairRibbonParams& params = {});
} // namespace Phantom::Physics
