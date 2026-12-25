#include "../pch.h"
#include "RigidBodySolver.h"
#include "../Collision/BroadPhase.h"
#include "../Collision/NarrowPhase.h"

#include <algorithm>
#include <cmath>

namespace Phantom {
namespace Physics {

namespace {
bool finiteVector(const Math::Vector3df& v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}
}

bool RigidBodySolver::validJointBodies(const JointParams& p) const {
    const auto registered = [&](const RigidBody* b) {
        return b && std::find(bodies_.begin(), bodies_.end(), b) != bodies_.end();
    };
    if (!registered(p.bodyA) || p.bodyA == p.bodyB || (p.bodyB && !registered(p.bodyB))) return false;
    return !p.bodyA->isStatic() || (p.bodyB && !p.bodyB->isStatic());
}

std::optional<JointId> RigidBodySolver::addDistanceJoint(const DistanceJointParams& p) {
    if (!validJointBodies(p) || !finiteVector(p.anchorA) || !finiteVector(p.anchorB) ||
        !std::isfinite(p.distance) || p.distance <= 0.f || nextJointId_ == 0) return std::nullopt;
    const JointId id = nextJointId_++;
    joints_.push_back(std::make_unique<DistanceJoint>(id, p));
    return id;
}

std::optional<JointId> RigidBodySolver::addBallJoint(const BallJointParams& p) {
    if (!validJointBodies(p) || !finiteVector(p.anchor) || nextJointId_ == 0) return std::nullopt;
    const JointId id = nextJointId_++;
    joints_.push_back(std::make_unique<BallJoint>(id, p));
    return id;
}

std::optional<JointId> RigidBodySolver::addHingeJoint(const HingeJointParams& p) {
    if (!validJointBodies(p) || !finiteVector(p.anchor) || !finiteVector(p.axis) ||
        !std::isfinite(glm::dot(p.axis, p.axis)) || glm::dot(p.axis, p.axis) < 1e-12f || nextJointId_ == 0)
        return std::nullopt;
    const JointId id = nextJointId_++;
    joints_.push_back(std::make_unique<HingeJoint>(id, p));
    return id;
}

std::optional<JointId> RigidBodySolver::addFixedJoint(const FixedJointParams& p) {
    if (!validJointBodies(p) || !finiteVector(p.anchor) || nextJointId_ == 0) return std::nullopt;
    const JointId id = nextJointId_++;
    joints_.push_back(std::make_unique<FixedJoint>(id, p));
    return id;
}

bool RigidBodySolver::removeJoint(JointId id) {
    const auto it = std::find_if(joints_.begin(), joints_.end(), [id](const auto& j) { return j->id() == id; });
    if (it == joints_.end()) return false;
    joints_.erase(it);
    return true;
}

void RigidBodySolver::clearJoints() { joints_.clear(); }

std::vector<JointState> RigidBodySolver::getJoints() const {
    std::vector<JointState> result;
    result.reserve(joints_.size());
    for (const auto& j : joints_) result.push_back(j->state());
    return result;
}

std::optional<JointState> RigidBodySolver::getJointState(JointId id) const {
    for (const auto& j : joints_) if (j->id() == id) return j->state();
    return std::nullopt;
}

std::optional<std::pair<int, int>> RigidBodySolver::bodyPair(const RigidBody* a, const RigidBody* b) const {
    if (!a || !b || a == b) return std::nullopt;
    const auto ia = std::find(bodies_.begin(), bodies_.end(), a);
    const auto ib = std::find(bodies_.begin(), bodies_.end(), b);
    if (ia == bodies_.end() || ib == bodies_.end()) return std::nullopt;
    return std::make_pair(static_cast<int>(std::min(ia, ib) - bodies_.begin()),
                          static_cast<int>(std::max(ia, ib) - bodies_.begin()));
}

bool RigidBodySolver::setContactMaterial(const RigidBody* a, const RigidBody* b, ContactMaterial m) {
    const auto pair = bodyPair(a, b);
    if (!pair || a->isTrigger || b->isTrigger || !std::isfinite(m.restitution) || m.restitution < 0.f || m.restitution > 1.f ||
        !std::isfinite(m.friction) || m.friction < 0.f || !std::isfinite(m.rollingResistance) || m.rollingResistance < 0.f) return false;
    pairMaterials_[*pair] = m;
    return true;
}

bool RigidBodySolver::clearContactMaterial(const RigidBody* a, const RigidBody* b) {
    const auto pair = bodyPair(a, b);
    if (!pair) return false;
    pairMaterials_.erase(*pair);
    return true;
}

RigidBodySolver::ContactMaterial RigidBodySolver::getContactMaterial(const RigidBody* a, const RigidBody* b) const {
    if (const auto pair = bodyPair(a, b))
        if (const auto it = pairMaterials_.find(*pair); it != pairMaterials_.end()) return it->second;
    return { std::min(a->restitution, b->restitution), (a->friction + b->friction) * .5f,
             std::max(a->rollingResistance, b->rollingResistance) };
}

void RigidBodySolver::clearBodies() {
    clearJoints();
    bodies_.clear();
    pairMaterials_.clear();
    clearContactHistory();
    snapshots_.clear();
    running_ = false;
}

void RigidBodySolver::saveSnapshot() {
    snapshots_.clear();
    for (const auto& b : bodies_) {
        snapshots_.push_back({
            b->position,
            b->orientation,
            b->linearVelocity,
            b->angularVelocity
        });
    }
}

void RigidBodySolver::reset() {
    for (size_t i = 0; i < bodies_.size() && i < snapshots_.size(); ++i) {
        bodies_[i]->position        = snapshots_[i].position;
        bodies_[i]->orientation     = snapshots_[i].orientation;
        bodies_[i]->linearVelocity  = snapshots_[i].linearVelocity;
        bodies_[i]->angularVelocity = snapshots_[i].angularVelocity;
        bodies_[i]->forceAccum      = Math::Vector3df(0.f);
        bodies_[i]->torqueAccum     = Math::Vector3df(0.f);
    }
    clearContactHistory();
    for (auto& joint : joints_) joint->reset();
    updateInertias();
}

void RigidBodySolver::step() {
    if (!running_) return;
    stepUnconditional();
}

void RigidBodySolver::stepUnconditional() {
    events_.clear();
    const int n = std::max(1, params_.substeps);
    if (n == 1) { stepOnce(timeStep); return; }

    // integrate() consumes the force accumulators; a force applied for this step acts on every sub-step.
    std::vector<Math::Vector3df> forces(bodies_.size()), torques(bodies_.size());
    for (size_t i = 0; i < bodies_.size(); ++i) { forces[i] = bodies_[i]->forceAccum; torques[i] = bodies_[i]->torqueAccum; }
    const float h = timeStep / static_cast<float>(n);
    for (int k = 0; k < n; ++k) {
        if (k > 0)
            for (size_t i = 0; i < bodies_.size(); ++i) { bodies_[i]->forceAccum = forces[i]; bodies_[i]->torqueAccum = torques[i]; }
        stepOnce(h);
    }
}

void RigidBodySolver::stepOnce(float dt) {

    updateInertias();
    applyGravity(dt);
    // Retain the legacy contact-only path. With joints, project velocities before
    // moving anchors, so even the first step respects a newly created constraint.
    const bool hasJoints = !joints_.empty();
    if (hasJoints) {
        for (auto* body : bodies_) body->integrateVelocities(dt);
    } else {
        integratePositions(dt);
    }
    // Contact impulses use the inertia tensor at the current solve pose.
    updateInertias();

    std::vector<std::pair<int, int>> pairs;
    broadPhase(pairs);

    contacts_.clear();
    narrowPhase(pairs);
    prepareContacts();
    solveConstraints(dt);
    if (hasJoints) {
        for (auto* body : bodies_) body->integratePose(dt);
        updateInertias();
    }
}

// ----------------------------------------------------------------- private --

void RigidBodySolver::updateInertias() {
    for (auto& b : bodies_)
        b->updateInertiaTensor();
}

void RigidBodySolver::applyGravity(float dt) {
    for (auto& b : bodies_) {
        if (!b->isStatic())
            b->linearVelocity += params_.gravity * dt;
    }
}

void RigidBodySolver::integratePositions(float dt) {
    for (auto& b : bodies_)
        b->integrate(dt);
}

void RigidBodySolver::broadPhase(std::vector<std::pair<int, int>>& pairs) {
    BroadPhase::detect(bodies_, pairs);
}

void RigidBodySolver::narrowPhase(const std::vector<std::pair<int, int>>& pairs) {
    std::map<std::pair<int, int>, bool> current;
    for (auto& [ia, ib] : pairs) {
        if (std::any_of(joints_.begin(), joints_.end(), [&](const auto& joint) {
            return joint->suppressesCollision(bodies_[ia], bodies_[ib]);
        })) continue;
        ContactManifold manifold;
        if (NarrowPhase::detect(*bodies_[ia], *bodies_[ib], manifold) &&
            !manifold.contacts.empty())
        {
            const auto key = std::minmax(ia, ib);
            const bool trigger = bodies_[ia]->isTrigger || bodies_[ib]->isTrigger;
            current.emplace(std::make_pair(key.first, key.second), trigger);
            if (!trigger) contacts_.push_back(std::move(manifold));
        }
    }
    for (const auto& [pair, trigger] : activePairs_)
        if (!current.contains(pair) || current.at(pair) != trigger)
            events_.push_back({pair.first, pair.second, ContactEventKind::End, trigger});
    for (const auto& [pair, trigger] : current)
        if (!activePairs_.contains(pair) || activePairs_.at(pair) != trigger)
            events_.push_back({pair.first, pair.second, ContactEventKind::Begin, trigger});
    activePairs_ = std::move(current);
}

void RigidBodySolver::prepareContacts() {
    for (auto& manifold : contacts_) {
        RigidBody* a = manifold.bodyA;
        RigidBody* b = manifold.bodyB;
        for (auto& cp : manifold.contacts) {
            Math::Vector3df rA  = cp.position - a->position;
            Math::Vector3df rB  = cp.position - b->position;
            Math::Vector3df vA  = a->linearVelocity + glm::cross(a->angularVelocity, rA);
            Math::Vector3df vB  = b->linearVelocity + glm::cross(b->angularVelocity, rB);
            float vn = glm::dot(vA - vB, cp.normal);
            cp.initialVelocity  = (vn < 0.f) ? -vn : 0.f;
            cp.accImpulse       = 0.f;
            cp.accFriction      = 0.f;
            cp.accRolling       = 0.f;
        }
    }
}

void RigidBodySolver::solveConstraints(float dt) {
    std::vector<ContactMaterial> materials;
    materials.reserve(contacts_.size());
    for (const auto& manifold : contacts_) materials.push_back(getContactMaterial(manifold.bodyA, manifold.bodyB));
    for (auto& joint : joints_) joint->prepare(dt, params_.baumgarteBeta);
    for (int iter = 0; iter < params_.solverIterations; ++iter) {
        solveContactIteration(dt, materials);
        for (auto& joint : joints_) joint->solveIteration();
    }
}

void RigidBodySolver::solveContactIteration(float dt, const std::vector<ContactMaterial>& materials) {
    for (size_t i = 0; i < contacts_.size(); ++i) {
        auto& manifold = contacts_[i];
        RigidBody* a  = manifold.bodyA;
        RigidBody* b  = manifold.bodyB;
        auto invIA = a->getInverseInertiaTensorWorld();
        auto invIB = b->getInverseInertiaTensorWorld();
        float e   = materials[i].restitution;
        float mu  = materials[i].friction;
        float rr  = materials[i].rollingResistance;

        for (auto& cp : manifold.contacts) {
            Math::Vector3df rA = cp.position - a->position;
            Math::Vector3df rB = cp.position - b->position;

            Math::Vector3df vA  = a->linearVelocity + glm::cross(a->angularVelocity, rA);
            Math::Vector3df vB  = b->linearVelocity + glm::cross(b->angularVelocity, rB);
            Math::Vector3df vRel = vA - vB;
            float vn = glm::dot(vRel, cp.normal);

            float bias = params_.baumgarteBeta / dt
                       * std::max(cp.penetration - params_.slop, 0.f);

            float K = a->inverseMass + b->inverseMass
                + glm::dot(cp.normal, glm::cross(invIA * glm::cross(rA, cp.normal), rA))
                + glm::dot(cp.normal, glm::cross(invIB * glm::cross(rB, cp.normal), rB));

            if (K < 1e-9f) continue;

            float lambda = -(vn - e * cp.initialVelocity - bias) / K;

            float newAcc = std::max(cp.accImpulse + lambda, 0.f);
            lambda        = newAcc - cp.accImpulse;
            cp.accImpulse = newAcc;

            Math::Vector3df J = lambda * cp.normal;
            a->applyImpulse( J, cp.position);
            b->applyImpulse(-J, cp.position);

            // Friction
            vA   = a->linearVelocity + glm::cross(a->angularVelocity, rA);
            vB   = b->linearVelocity + glm::cross(b->angularVelocity, rB);
            vRel = vA - vB;

            Math::Vector3df vTangent = vRel - glm::dot(vRel, cp.normal) * cp.normal;
            float vt = glm::length(vTangent);

            if (vt > 1e-6f && mu > 0.f) {
                Math::Vector3df tangent = vTangent / vt;
                float Kt = a->inverseMass + b->inverseMass
                    + glm::dot(tangent, glm::cross(invIA * glm::cross(rA, tangent), rA))
                    + glm::dot(tangent, glm::cross(invIB * glm::cross(rB, tangent), rB));

                if (Kt > 1e-9f) {
                    float lambdaF  = -vt / Kt;
                    float maxF     = mu * cp.accImpulse;
                    float newAccF  = std::max(-maxF, std::min(cp.accFriction + lambdaF, maxF));
                    lambdaF        = newAccF - cp.accFriction;
                    cp.accFriction = newAccF;

                    Math::Vector3df Jf = lambdaF * tangent;
                    a->applyImpulse( Jf, cp.position);
                    b->applyImpulse(-Jf, cp.position);
                }
            }

            // Rolling resistance: damps the angular velocity about axes lying in the contact plane,
            // limited by rr * normal impulse so it behaves like a torque proportional to the load.
            if (rr > 0.f && cp.accImpulse > 0.f) {
                Math::Vector3df wRel = a->angularVelocity - b->angularVelocity;
                Math::Vector3df wRoll = wRel - glm::dot(wRel, cp.normal) * cp.normal;
                float wr = glm::length(wRoll);
                if (wr > 1e-6f) {
                    Math::Vector3df u = wRoll / wr;
                    float Kr = glm::dot(u, (invIA + invIB) * u);
                    if (Kr > 1e-9f) {
                        float lambdaR = -wr / Kr;
                        float maxR    = rr * cp.accImpulse;
                        float newAccR = std::max(0.f, std::min(cp.accRolling - lambdaR, maxR));
                        float dR      = newAccR - cp.accRolling;
                        cp.accRolling = newAccR;
                        a->angularVelocity -= invIA * (dR * u);
                        b->angularVelocity += invIB * (dR * u);
                    }
                }
            }
        }
    }
}

} // namespace Physics
} // namespace Phantom
