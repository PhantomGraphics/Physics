#pragma once

#include <cstdint>
#include <vector>
#include "SoftMesh.h"

namespace Phantom {
namespace Physics {

// 粒子ベースの自己衝突検出・応答（Space::CompactSpaceHash によるブロードフェーズ）。
// mesh.edges で直接繋がっている粒子ペアは構造制約と競合するため対象外。
// cellSize は thickness 以上を推奨（3x3x3 近傍探索で取りこぼしを防ぐため）。
class SelfCollision {
public:
    struct Params {
        float thickness = 0.02f;
        float cellSize  = 0.1f;
        // Rest shape (optional): pairs already closer than the thickness there are left alone,
        // otherwise they would fight the constraints that hold them together.
        const std::vector<Math::Vector3df>* rest = nullptr;
    };

    void update(SoftMesh& mesh, Params p);

private:
    // Edge keys of the mesh last seen, sorted (rebuilt only when the mesh changes).
    const SoftMesh*       mesh_      = nullptr;
    size_t                edgeCount_ = 0;
    std::vector<uint64_t> connected_;
};

} // namespace Physics
} // namespace Phantom
