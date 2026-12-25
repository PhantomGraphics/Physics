# Camera-facing hair ribbons

`Core/Hair/HairRibbon.h` adds CPU render geometry to `PhysicsCore`. It consumes strand
centerlines from simulation, cached frames or `HairFollowers`. It does not step a
solver or change guide density. The result is an indexed triangle mesh with
positions, normals and UV coordinates; no Vulkan device or window is required.

```cpp
#include "Physics/Core/Hair/HairRibbon.h"

Phantom::Physics::HairRibbonMesh mesh;
Phantom::Physics::HairRibbonView view;
view.position = cameraPosition; // same coordinate space as the particle positions
Phantom::Physics::HairRibbonParams style;
style.width = 0.004f;           // full width, not radius
style.tipWidthRatio = 0.05f;
style.doubleSided = true;

// guides is a HairStrands; its ranges partition its particle array.
std::vector<size_t> offsets{0};
for (const auto& range : guides.ranges())
    offsets.push_back(range.offset + range.count);
if (Phantom::Physics::generateHairRibbon(
        mesh, guides.particles().positions, offsets, view, style)) {
    // Upload mesh.vertices / mesh.indices to the application's triangle renderer.
}
```

Rebuild when the camera or centerlines move. The camera and centerlines must
share a coordinate space: either world space, or transform the camera into hair
object space first. Width is measured in that space; object scaling also scales
the rendered width. For orthographic cameras set `view.orthographic = true` and
`view.direction` to the direction **toward** the camera (opposite its forward
direction). Perspective ribbons use the direction from each particle to the eye.

For uniformly sampled followers, use `followers.positions()` and offsets
`{0, pointsPerStrand, 2*pointsPerStrand, ..., particleCount}`. This permits more
render strands without additional simulated particles. It reuses the existing
`HairFollowers` interpolation rather than adding another solver.

Each centerline point produces two front vertices. Width tapers linearly in arc
length, and `v` is normalized arc length while `u` crosses the ribbon. With
`doubleSided`, each strand also receives a duplicated back surface with opposite
normals and winding, so it remains visible with ordinary back-face culling.
The total is four vertices per particle and twelve indices per segment (half
these counts for single-sided output). Hair tips with ratio zero intentionally
produce a degenerate triangle at the final segment.

Parallel view/tangent directions use the previous width direction projected onto
the tangent plane, then a deterministic perpendicular fallback. Repeated or fully
collapsed points remain finite. A strand viewed exactly end-on still has zero
projected length; this API does not invent a visible length or a minimum pixel
width. It also does not solve inter-strand transparency, coverage antialiasing,
anisotropic hair shading or curve export.

Offsets must strictly partition the input into strands of at least two points.
There is a one-million-particle limit. Non-finite data, invalid topology or invalid
settings return `false` and preserve the existing output. Empty particles with
offsets `{0}` return an empty mesh. The caller owns the result and the camera
update/upload scheduling. This is a C++ library API; PhantomStudio's managed hair
mesh path is not changed by this addition.

Validation: Release `PhysicsTest --gtest_filter=Hair*` passed 68 tests, including
six new tests for camera alignment, arc-length taper, orthographic framing,
back-face winding/normals, degenerate inputs, and independent follower density.
GPU images and real-time performance have not been measured for this API.
