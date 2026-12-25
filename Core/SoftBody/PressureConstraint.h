#pragma once

#include <vector>
#include "../Common/IConstraint.h"
#include "SoftMesh.h"

namespace Phantom {
namespace Physics {

// 閉じた表面の体積を目標値へ寄せる制約（内圧）。
// C = V(surface) - targetVolume,  V = Σ dot(p_a, cross(p_b, p_c)) / 6（外向き面の向きで正）
// faces は外向き（反時計回りが外側）の三角形で、すべての辺がちょうど 2 面で共有されていること。
// targetVolume を静止体積より大きくすると膨らみ、小さくすると縮む。
struct PressureConstraint : IConstraint {
    std::vector<SoftFace> faces;
    float                 targetVolume = 0.f;

    // faces が参照する粒子を集めて内部のインデックス表を作る（project() の前に 1 回呼ぶ）
    void build(size_t particleCount);

    void project(SoftParticleSoA& particles, float alphaHat) override;

    // predicted ではなく positions で測った現在の表面体積
    float surfaceVolume(const SoftParticleSoA& particles) const;

private:
    std::vector<int>             nodes_;       // faces が参照する粒子（重複なし）
    std::vector<int>             localIndex_;  // 粒子 -> nodes_ 内の位置（未参照は -1）
    std::vector<Math::Vector3df> gradients_;   // project() の作業領域
};

} // namespace Physics
} // namespace Phantom
