#include "RigidBodyCollider.h"
#include "Physics/Core/RigidBody/RigidBody.h"
#include "Physics/Core/Collision/ICollisionShape.h"
#include "ContactFriction.h"

namespace Phantom {
namespace Physics {

void RigidBodyCollider::resolve(SoftParticleSoA& particles, size_t i) const {
    if (!body_ || !body_->shape) return;

    Math::Vector3df& predicted = particles.predicted[i];
    float dist = body_->shape->getSignedDistance(predicted, body_->position, body_->orientation);
    if (dist < margin_) {
        Math::Vector3df n = body_->shape->getSurfaceNormal(predicted, body_->position, body_->orientation);
        const Math::Vector3df before = predicted;
        predicted += (margin_ - dist) * n;
        applyContactFriction(particles, i, before, friction);
    }
}

} // namespace Physics
} // namespace Phantom
