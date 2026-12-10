#include "PressureConstraint.h"

#include <cmath>

namespace Phantom {
namespace Physics {

void PressureConstraint::build(size_t particleCount) {
    nodes_.clear();
    localIndex_.assign(particleCount, -1);
    for (const auto& f : faces) {
        for (int v : { f.a, f.b, f.c }) {
            if (v < 0 || static_cast<size_t>(v) >= particleCount) continue;
            if (localIndex_[v] < 0) {
                localIndex_[v] = static_cast<int>(nodes_.size());
                nodes_.push_back(v);
            }
        }
    }
    gradients_.assign(nodes_.size(), Math::Vector3df{ 0.f, 0.f, 0.f });
}

float PressureConstraint::surfaceVolume(const SoftParticleSoA& particles) const {
    double v = 0.0;
    for (const auto& f : faces) {
        const auto& a = particles.positions[f.a];
        const auto& b = particles.positions[f.b];
        const auto& c = particles.positions[f.c];
        v += glm::dot(a, glm::cross(b, c));
    }
    return static_cast<float>(v / 6.0);
}

void PressureConstraint::project(SoftParticleSoA& particles, float alphaHat) {
    if (nodes_.empty()) return;

    using Vec3 = Math::Vector3df;
    for (auto& g : gradients_) g = Vec3{ 0.f, 0.f, 0.f };

    double volume = 0.0;
    for (const auto& f : faces) {
        const Vec3& pa = particles.predicted[f.a];
        const Vec3& pb = particles.predicted[f.b];
        const Vec3& pc = particles.predicted[f.c];
        volume += glm::dot(pa, glm::cross(pb, pc));
        gradients_[localIndex_[f.a]] += glm::cross(pb, pc) / 6.f;
        gradients_[localIndex_[f.b]] += glm::cross(pc, pa) / 6.f;
        gradients_[localIndex_[f.c]] += glm::cross(pa, pb) / 6.f;
    }
    const float C = static_cast<float>(volume / 6.0) - targetVolume;
    if (std::abs(C) < 1e-10f) return;

    float w = 0.f;
    for (size_t k = 0; k < nodes_.size(); ++k)
        w += particles.inverseMasses[nodes_[k]] * glm::dot(gradients_[k], gradients_[k]);
    if (w < 1e-10f) return;

    const float dLambda = -(C + alphaHat * lambda) / (w + alphaHat);
    lambda += dLambda;
    for (size_t k = 0; k < nodes_.size(); ++k) {
        const int i = nodes_[k];
        particles.predicted[i] += particles.inverseMasses[i] * dLambda * gradients_[k];
    }
}

} // namespace Physics
} // namespace Phantom
