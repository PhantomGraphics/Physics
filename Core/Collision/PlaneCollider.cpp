#include "PlaneCollider.h"
#include "../Boundary/PlaneBoundary.h"
#include "ContactFriction.h"

namespace Phantom {
namespace Physics {

void PlaneCollider::resolve(SoftParticleSoA& particles, size_t i) const {
    const Math::Vector3df before = particles.predicted[i];
    particles.predicted[i] = PlaneBoundary(normal, offset).clampPosition(before);
    applyContactFriction(particles, i, before, friction);
}

} // namespace Physics
} // namespace Phantom
