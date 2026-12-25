#pragma once

#include <algorithm>
#include <cstddef>
#include "../Common/SoftParticle.h"

namespace Phantom {
namespace Physics {

// 位置ベースのクーロン摩擦（Müller et al. 2007）。
// コライダーが predicted を押し戻した後に呼ぶ。`before` は押し戻す前の predicted。
// 押し戻した量（= 食い込み深さ d、方向 = 接触法線）から、このサブステップの接線方向の移動のうち
// μ·d までを打ち消す（それより小さい接線移動は完全に止まる = 静止摩擦）。
// コライダー自身の動きは考慮しない（静的コライダー前提）。friction <= 0 なら何もしない。
inline void applyContactFriction(SoftParticleSoA& particles, size_t i,
                                 const Math::Vector3df& before, float friction) {
    if (!(friction > 0.f)) return;
    const Math::Vector3df push = particles.predicted[i] - before;
    const float depth = glm::length(push);
    if (depth < 1e-12f) return;
    const Math::Vector3df normal = push / depth;
    const Math::Vector3df move = particles.predicted[i] - particles.positions[i];
    const Math::Vector3df tangent = move - normal * glm::dot(move, normal);
    const float length = glm::length(tangent);
    if (length < 1e-12f) return;
    particles.predicted[i] -= tangent * std::min(1.f, friction * depth / length);
}

} // namespace Physics
} // namespace Phantom
