#pragma once

#include "ISoftCollider.h"

namespace Phantom {
namespace Physics {

class RigidBody;

// Physics/Fluid の RigidBody (ICollisionShape ベースの SDF) を
// ISoftCollider として包むアダプタ。RigidBody は非所有（外部の
// RigidBodyWorld 等が生存期間を管理する）。
class RigidBodyCollider : public ISoftCollider {
public:
    explicit RigidBodyCollider(RigidBody* body) : body_(body) {}

    void resolve(SoftParticleSoA& particles, size_t i) const override;

    RigidBody* getBody() const { return body_; }

    /** @brief Particles are kept this far outside the surface. A triangle mesh has no inside
     * (its distance is never negative), so it only collides with a margin above 0. */
    void setMargin(float margin) { margin_ = margin; }

private:
    RigidBody* body_ = nullptr;
    float      margin_ = 0.f;
};

} // namespace Physics
} // namespace Phantom
