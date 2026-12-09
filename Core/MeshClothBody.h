#pragma once

#include <vector>
#include "ISoftBody.h"
#include "CGLib/Math/Core/Vector3d.h"

namespace Phantom {
namespace Physics {

struct MeshClothParams {
    std::vector<Math::Vector3df> positions;   // one particle per vertex; weld duplicates beforehand
    std::vector<SoftFace>        triangles;   // indices must be in range and distinct
    std::vector<int>             pins;        // particle indices that never move by themselves
    float distAlpha = 0.f;                    // stretch compliance (0 = rigid)
    float bendAlpha = 1e-7f;                  // bend compliance
};

// Cloth from an arbitrary triangle mesh: a distance constraint per edge, a bend constraint per
// pair of triangles sharing an edge. Particle mass follows the vertex area (the average is 1).
class MeshClothBody : public ISoftBody {
public:
    explicit MeshClothBody(const MeshClothParams& p);

    void            build(XPBDSolver& solver) override;
    SoftMesh&       getMesh()                 override { return mesh_; }
    const SoftMesh& getMesh()           const override { return mesh_; }

private:
    struct Hinge { int i0, i1, i2, i3; };

    MeshClothParams    params_;
    SoftMesh           mesh_;
    std::vector<Hinge> hinges_;
};

} // namespace Physics
} // namespace Phantom
