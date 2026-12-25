#include "../pch.h"
#include "Joint.h"
#include <algorithm>
#include <cmath>

namespace Phantom::Physics {
namespace {
using V = Math::Vector3df;
using Q = Math::Quaternion;
V perpendicular(const V& n) {
    return glm::normalize(glm::cross(n, std::abs(n.x) < .8f ? V(1,0,0) : V(0,1,0)));
}
}

const char* jointTypeName(JointType type) {
    switch (type) {
    case JointType::Distance: return "Distance";
    case JointType::Ball: return "Ball";
    case JointType::Hinge: return "Hinge";
    case JointType::Fixed: return "Fixed";
    }
    return "Unknown";
}

Joint::Joint(JointId id, JointType type, const JointParams& p, const V& pa, const V& pb,
             const V& axis, float distance)
    : id_(id), type_(type), a_(p.bodyA), b_(p.bodyB), collideConnected_(p.collideConnected),
      localA_(glm::inverse(a_->orientation) * (pa - a_->position)),
      localB_(b_ ? glm::inverse(b_->orientation) * (pb - b_->position) : pb),
      axisA_(glm::inverse(a_->orientation) * axis),
      axisB_(b_ ? glm::inverse(b_->orientation) * axis : axis),
      relativeOrientation_(b_ ? glm::inverse(b_->orientation) * a_->orientation : a_->orientation),
      distance_(distance) {}

JointState Joint::state() const {
    JointState s;
    s.id = id_; s.type = type_; s.bodyA = a_; s.bodyB = b_; s.collideConnected = collideConnected_;
    s.anchorA = a_->position + a_->orientation * localA_;
    s.anchorB = b_ ? b_->position + b_->orientation * localB_ : localB_;
    s.axisA = glm::normalize(a_->orientation * axisA_);
    s.axisB = glm::normalize(b_ ? b_->orientation * axisB_ : axisB_);
    s.positionError = glm::length(s.anchorA - s.anchorB);
    if (type_ == JointType::Distance) s.positionError = std::abs(s.positionError - distance_);
    s.angularError = glm::length(rotationError(s));
    return s;
}

V Joint::rotationError(const JointState& s) const {
    if (type_ == JointType::Hinge) {
        V cross = glm::cross(s.axisB, s.axisA);
        float sinAngle = glm::length(cross);
        float cosAngle = std::clamp(glm::dot(s.axisA, s.axisB), -1.f, 1.f);
        if (sinAngle > 1e-6f) return cross * (std::atan2(sinAngle, cosAngle) / sinAngle);
        return cosAngle < 0.f ? perpendicular(s.axisA) * 3.14159265358979323846f : V(0.f);
    }
    if (type_ == JointType::Fixed) {
        Q target = b_ ? b_->orientation * relativeOrientation_ : relativeOrientation_;
        Q error = glm::normalize(a_->orientation * glm::inverse(target));
        if (error.w < 0.f) error = -error;
        V v(error.x, error.y, error.z);
        float len = glm::length(v);
        return len > 1e-7f ? v * (2.f * std::atan2(len, error.w) / len) : 2.f * v;
    }
    return V(0.f);
}

bool Joint::suppressesCollision(const RigidBody* a, const RigidBody* b) const {
    return !collideConnected_ && b_ && ((a == a_ && b == b_) || (a == b_ && b == a_));
}

void Joint::reset() { rowCount_ = 0; rows_ = {}; }

void Joint::addRow(const V& n, float error, bool angular, const JointState& s, float biasScale) {
    Row& row = rows_[rowCount_++];
    row.linear = angular ? V(0.f) : n;
    row.angularA = angular ? n : glm::cross(s.anchorA - a_->position, n);
    row.angularB = angular ? -n : (b_ ? -glm::cross(s.anchorB - b_->position, n) : V(0.f));
    float k = 0.f;
    if (!a_->isStatic()) k += a_->inverseMass * glm::dot(row.linear, row.linear)
        + glm::dot(row.angularA, a_->getInverseInertiaTensorWorld() * row.angularA);
    if (b_ && !b_->isStatic()) k += b_->inverseMass * glm::dot(row.linear, row.linear)
        + glm::dot(row.angularB, b_->getInverseInertiaTensorWorld() * row.angularB);
    row.mass = k > 1e-9f ? 1.f / k : 0.f;
    row.bias = biasScale * error;
}

void Joint::prepare(float dt, float beta) {
    reset();
    if (!(dt > 0.f) || !std::isfinite(dt)) return;
    const auto s = state();
    const V delta = s.anchorA - s.anchorB;
    const float scale = beta / dt;
    if (type_ == JointType::Distance) {
        float len = glm::length(delta);
        // A collapsed distance joint still needs a deterministic separating direction.
        addRow(len > 1e-7f ? delta / len : s.axisA, len - distance_, false, s, scale);
        prepareMass();
        return;
    }
    for (int i = 0; i < 3; ++i) {
        V n(0.f); n[i] = 1.f;
        addRow(n, delta[i], false, s, scale);
    }
    V error = rotationError(s);
    if (type_ == JointType::Hinge) {
        V u = perpendicular(s.axisA), v = glm::cross(s.axisA, u);
        addRow(u, glm::dot(error, u), true, s, scale);
        addRow(v, glm::dot(error, v), true, s, scale);
    } else if (type_ == JointType::Fixed) {
        for (int i = 0; i < 3; ++i) {
            V n(0.f); n[i] = 1.f;
            addRow(n, error[i], true, s, scale);
        }
    }
    prepareMass();
}

void Joint::prepareMass() {
    // Solve each joint as a small block. Scalar row relaxation converges slowly
    // for a fixed joint whose anchor is far from a small body's centre of mass.
    // Double precision reduces cancellation in the coupled linear/angular inverse.
    double augmented[6][12]{};
    inverseMass_ = {};
    for (unsigned i = 0; i < rowCount_; ++i) {
        for (unsigned j = 0; j < rowCount_; ++j) {
            const auto& x = rows_[i]; const auto& y = rows_[j];
            const auto dot = [](const V& u, const V& v) { return glm::dot(glm::dvec3(u),glm::dvec3(v)); };
            double k = 0.;
            if (!a_->isStatic()) k += a_->inverseMass * dot(x.linear,y.linear)
                + dot(x.angularA, a_->getInverseInertiaTensorWorld() * y.angularA);
            if (b_ && !b_->isStatic()) k += b_->inverseMass * dot(x.linear,y.linear)
                + dot(x.angularB, b_->getInverseInertiaTensorWorld() * y.angularB);
            augmented[i][j] = k;
        }
        augmented[i][rowCount_ + i] = 1.;
    }
    for (unsigned col = 0; col < rowCount_; ++col) {
        unsigned pivot = col;
        for (unsigned r = col + 1; r < rowCount_; ++r)
            if (std::abs(augmented[r][col]) > std::abs(augmented[pivot][col])) pivot = r;
        if (std::abs(augmented[pivot][col]) < 1e-9) {
            // Degenerate inertia: fall back to independent supported rows.
            for (unsigned i=0; i<rowCount_; ++i) inverseMass_[i][i] = rows_[i].mass;
            return;
        }
        for (unsigned c=0; c<2*rowCount_; ++c) std::swap(augmented[col][c],augmented[pivot][c]);
        const double diagonal = augmented[col][col];
        for (unsigned c=0; c<2*rowCount_; ++c) augmented[col][c] /= diagonal;
        for (unsigned r=0; r<rowCount_; ++r) if (r != col) {
            const double scale = augmented[r][col];
            for (unsigned c=0; c<2*rowCount_; ++c) augmented[r][c] -= scale * augmented[col][c];
        }
    }
    for (unsigned i=0; i<rowCount_; ++i)
        for (unsigned j=0; j<rowCount_; ++j) inverseMass_[i][j] = augmented[i][rowCount_+j];
}

void Joint::solveIteration() {
    std::array<double,6> rhs{};
    for (unsigned i=0; i<rowCount_; ++i) {
        const auto& row = rows_[i];
        rhs[i] = glm::dot(row.linear, a_->linearVelocity) + glm::dot(row.angularA, a_->angularVelocity) + row.bias;
        if (b_) rhs[i] += -glm::dot(row.linear,b_->linearVelocity) + glm::dot(row.angularB,b_->angularVelocity);
    }
    for (unsigned i = 0; i < rowCount_; ++i) {
        auto& row = rows_[i];
        double correction = 0.;
        for (unsigned j=0; j<rowCount_; ++j) correction -= inverseMass_[i][j] * rhs[j];
        const float impulse = static_cast<float>(correction);
        row.impulse += impulse;
        if (!a_->isStatic()) {
            a_->linearVelocity += a_->inverseMass * impulse * row.linear;
            a_->angularVelocity += a_->getInverseInertiaTensorWorld() * (impulse * row.angularA);
        }
        if (b_ && !b_->isStatic()) {
            b_->linearVelocity -= b_->inverseMass * impulse * row.linear;
            b_->angularVelocity += b_->getInverseInertiaTensorWorld() * (impulse * row.angularB);
        }
    }
}
} // namespace Phantom::Physics
