#include "SelfCollision.h"
#include "CGLib/Space/Core/CompactSpaceHash.h"

#include <algorithm>
#include <cmath>

namespace Phantom {
namespace Physics {

void SelfCollision::update(SoftMesh& mesh, Params p) {
    if (p.cellSize <= 1e-8f) return;
    auto& particles = mesh.particles;
    const int n = static_cast<int>(particles.size());
    if (n < 2) return;

    // 構造エッジで直接繋がっている粒子ペアは自己衝突の対象から除外
    const auto key = [](int a, int b) {
        const auto [lo, hi] = std::minmax(a, b);
        return (static_cast<uint64_t>(lo) << 32) | static_cast<uint32_t>(hi);
    };
    if (mesh_ != &mesh || edgeCount_ != mesh.edges.size()) {
        mesh_ = &mesh;
        edgeCount_ = mesh.edges.size();
        connected_.clear();
        for (const auto& e : mesh.edges)
            connected_.push_back(key(e.a, e.b));
        std::sort(connected_.begin(), connected_.end());
    }
    const bool hasRest = p.rest && p.rest->size() == particles.size();

    Space::CompactSpaceHash grid(p.cellSize, n * 2);
    for (int i = 0; i < n; ++i)
        grid.add(particles.predicted[i]);

    for (int i = 0; i < n; ++i) {
        float wi = particles.inverseMasses[i];

        for (int j : grid.findNeighborIndices(i)) {
            if (j <= i) continue;  // 各ペアを一度だけ処理


            float wj = particles.inverseMasses[j];
            float wSum = wi + wj;
            if (wSum < 1e-8f) continue;

            Math::Vector3df diff = particles.predicted[j] - particles.predicted[i];
            float dist = glm::length(diff);
            if (dist >= p.thickness || dist < 1e-8f) continue;
            if (std::binary_search(connected_.begin(), connected_.end(), key(i, j))) continue;
            if (hasRest && glm::length((*p.rest)[j] - (*p.rest)[i]) < p.thickness) continue;

            Math::Vector3df n = diff / dist;
            float penetration = p.thickness - dist;
            Math::Vector3df correction = n * penetration;

            particles.predicted[i] -= correction * (wi / wSum);
            particles.predicted[j] += correction * (wj / wSum);
        }
    }
}

} // namespace Physics
} // namespace Phantom
