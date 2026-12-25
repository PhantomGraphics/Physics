#include "XPBDSolver.h"
#include <algorithm>
#include <cmath>

namespace Phantom {
namespace Physics {

void XPBDSolver::setMesh(SoftMesh* mesh) {
    mesh_ = mesh;
    restPositions_.clear();
    if (mesh_) {
        restPositions_ = mesh_->particles.positions;
    }
}

void XPBDSolver::addConstraint(std::unique_ptr<IConstraint> c) {
    constraints_.push_back(std::move(c));
}

void XPBDSolver::clearConstraints() {
    constraints_.clear();
}

void XPBDSolver::addCollider(ISoftCollider* c) {
    colliders_.push_back(c);
}

void XPBDSolver::reset() {
    if (!mesh_) return;
    auto& particles = mesh_->particles;
    for (size_t i = 0; i < particles.size() && i < restPositions_.size(); ++i) {
        particles.positions[i]  = restPositions_[i];
        particles.predicted[i]  = restPositions_[i];
        particles.velocities[i] = { 0.f, 0.f, 0.f };
        particles.forces[i]     = { 0.f, 0.f, 0.f };
    }
}

void XPBDSolver::step() {
    if (!mesh_) return;
    if (!std::isfinite(params_.timeStep) || params_.timeStep <= 0.f ||
        params_.numSubsteps <= 0 || params_.numIterations <= 0) return;

    const int substeps = requiredSubsteps();
    float dt = params_.timeStep / static_cast<float>(substeps);
    if (!std::isfinite(dt) || dt <= 0.f) return;
    float alphaHat = 0.f;  // 各制約で個別に計算（dt² で割る）

    for (int s = 0; s < substeps; ++s) {
        applyExternalForces(dt);
        applyAir(dt);
        predictPositions(dt);

        // サブステップ冒頭で λ を 0 リセット
        for (auto& c : constraints_)
            c->resetLambda();

        projectConstraints(dt);
        resolveCollisions();
        resolveSelfCollision();
        updateVelocities(dt);
    }
    (void)alphaHat;
}

int XPBDSolver::requiredSubsteps() const {
    int substeps = params_.numSubsteps;
    if (!(params_.maxDisplacement > 0.f)) return substeps;
    // 1 ステップのあいだに重力・風で増える分も見込んだ最大速度
    float speed = 0.f;
    const auto& particles = mesh_->particles;
    for (size_t i = 0; i < particles.size(); ++i)
        if (!particles.isPinned(i)) speed = std::max(speed, glm::length(particles.velocities[i]));
    speed += glm::length(params_.gravity + params_.wind) * params_.timeStep;
    const float need = std::ceil(speed * params_.timeStep / params_.maxDisplacement);
    if (!std::isfinite(need)) return substeps;
    return std::clamp(static_cast<int>(std::min(need, 1e6f)), substeps, std::max(substeps, params_.maxSubsteps));
}

void XPBDSolver::applyExternalForces(float dt) {
    Math::Vector3df ext = params_.gravity + params_.wind;
    auto& particles = mesh_->particles;
    for (size_t i = 0; i < particles.size(); ++i) {
        if (!particles.isPinned(i))
            particles.velocities[i] += dt * (ext + particles.forces[i] * particles.inverseMasses[i]);
    }
}

void XPBDSolver::applyAir(float dt) {
    if (!(params_.airDrag > 0.f)) return;
    auto& particles = mesh_->particles;
    const float k = std::min(params_.airDrag * dt, 1.f);
    for (const auto& f : mesh_->faces) {
        const auto& pa = particles.positions[f.a];
        const auto normal = glm::cross(particles.positions[f.b] - pa, particles.positions[f.c] - pa);
        const float length = glm::length(normal);
        if (length < 1e-10f) continue;
        const auto n = normal / length;
        const auto velocity = (particles.velocities[f.a] + particles.velocities[f.b] + particles.velocities[f.c]) / 3.f;
        // A particle is shared by about six triangles, so each contributes a sixth.
        const auto change = n * (glm::dot(params_.airVelocity - velocity, n) * k / 6.f);
        for (int i : { f.a, f.b, f.c })
            if (!particles.isPinned(i))
                particles.velocities[i] += change;
    }
}

void XPBDSolver::predictPositions(float dt) {
    auto& particles = mesh_->particles;
    for (size_t i = 0; i < particles.size(); ++i) {
        if (!particles.isPinned(i))
            particles.predicted[i] = particles.positions[i] + dt * particles.velocities[i];
        else
            particles.predicted[i] = particles.positions[i];
    }
}

void XPBDSolver::projectConstraints(float dt) {
    float dt2 = dt * dt;
    for (int iter = 0; iter < params_.numIterations; ++iter) {
        for (auto& c : constraints_) {
            float aHat = (dt2 > 1e-12f) ? c->alpha / dt2 : 0.f;
            c->project(mesh_->particles, aHat);
        }
    }
}

void XPBDSolver::resolveCollisions() {
    auto& particles = mesh_->particles;
    for (size_t i = 0; i < particles.size(); ++i) {
        if (particles.isPinned(i)) continue;
        for (auto* col : colliders_)
            col->resolve(particles, i);
    }
}

void XPBDSolver::resolveSelfCollision() {
    if (!params_.selfCollisionEnabled) return;
    selfCollision_.update(*mesh_, { params_.selfCollisionThickness, params_.selfCollisionCellSize,
        params_.selfCollisionSkipRestNeighbors ? &restPositions_ : nullptr });
}

void XPBDSolver::updateVelocities(float dt) {
    auto& particles = mesh_->particles;
    for (size_t i = 0; i < particles.size(); ++i) {
        if (!particles.isPinned(i)) {
            particles.velocities[i] = (particles.predicted[i] - particles.positions[i]) / dt;
            particles.velocities[i] *= params_.damping;
        }
        particles.positions[i] = particles.predicted[i];
    }
}

} // namespace Physics
} // namespace Phantom
