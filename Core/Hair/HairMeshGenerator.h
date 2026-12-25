#pragma once
#include "HairGenerator.h"
#include <cstdint>
#include <vector>

namespace Phantom::Physics {

struct HairMeshParams {
    int strands = 500;
    int particlesPerStrand = 12;
    float length = 0.3f; // metres of arc length, before variation
    // 0 grows each strand straight along the surface normal; 1 turns it fully toward `down` by the tip.
    float droop = 0.5f;
    Math::Vector3df down{0.f, -1.f, 0.f}; // in the same space as the mesh; need not be normalised
    HairVariationParams variation; // rootJitter is unused: roots are sampled over the surface
};

// Deterministic guides rooted on a triangle mesh (area-uniform over its surface). Each root frame maps
// local +Y to the interpolated surface normal; rest positions are root-local with the first point at the
// origin. `sourceTriangles` (optional) receives the triangle each root was sampled from.
// Triangles with an index out of range or no area are ignored. Invalid input preserves the outputs.
bool generateHairFromMesh(std::vector<HairStrandInput>& output,
                          const std::vector<Math::Vector3df>& positions,
                          const std::vector<uint32_t>& triangles,
                          const HairMeshParams& params,
                          std::vector<uint32_t>* sourceTriangles = nullptr);

} // namespace Phantom::Physics
