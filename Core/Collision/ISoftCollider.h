#pragma once

#include <cstddef>
#include "../Common/SoftParticle.h"

namespace Phantom {
namespace Physics {

struct ISoftCollider {
    // 接触時のクーロン摩擦係数（0 = 摩擦なし）。ContactFriction.h の位置ベース摩擦で使う。
    float friction = 0.f;

    virtual void resolve(SoftParticleSoA& particles, size_t i) const = 0;
    virtual ~ISoftCollider() = default;
};

} // namespace Physics
} // namespace Phantom
