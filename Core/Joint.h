#pragma once

#include "RigidBody.h"
#include <array>
#include <cstdint>

namespace Phantom::Physics {

using JointId = uint64_t;
enum class JointType { Distance, Ball, Hinge, Fixed };
const char* jointTypeName(JointType type);

// All anchors and axes are world-space at creation. bodyB == nullptr means world.
// Bodies must remain registered and alive until the joint is removed.
struct JointParams {
    RigidBody* bodyA = nullptr;
    RigidBody* bodyB = nullptr;
    bool collideConnected = false;
};
struct DistanceJointParams : JointParams {
    Math::Vector3df anchorA{0.f}, anchorB{0.f};
    float distance = 1.f;
};
struct BallJointParams : JointParams { Math::Vector3df anchor{0.f}; };
struct HingeJointParams : BallJointParams { Math::Vector3df axis{0.f, 1.f, 0.f}; };
struct FixedJointParams : BallJointParams {};

struct JointState {
    JointId id = 0;
    JointType type = JointType::Ball;
    const RigidBody* bodyA = nullptr;
    const RigidBody* bodyB = nullptr;
    bool collideConnected = false;
    Math::Vector3df anchorA{0.f}, anchorB{0.f};
    Math::Vector3df axisA{0.f}, axisB{0.f};
    float positionError = 0.f; // absolute distance error / anchor separation, metres
    float angularError = 0.f;  // constrained rotation error, radians
};

class Joint {
public:
    virtual ~Joint() = default;
    JointState state() const;
    JointId id() const { return id_; }
    bool suppressesCollision(const RigidBody* a, const RigidBody* b) const;
    void prepare(float dt, float beta);
    void solveIteration();
    void reset();

protected:
    Joint(JointId id, JointType type, const JointParams& p,
          const Math::Vector3df& anchorA, const Math::Vector3df& anchorB,
          const Math::Vector3df& axis = {0.f, 1.f, 0.f}, float distance = 0.f);

private:
    struct Row {
        Math::Vector3df linear{0.f}, angularA{0.f}, angularB{0.f};
        float mass = 0.f, bias = 0.f, impulse = 0.f;
    };
    JointId id_;
    JointType type_;
    RigidBody* a_;
    RigidBody* b_;
    bool collideConnected_;
    Math::Vector3df localA_, localB_, axisA_, axisB_;
    Math::Quaternion relativeOrientation_;
    float distance_;
    std::array<Row, 6> rows_{};
    std::array<std::array<double, 6>, 6> inverseMass_{};
    unsigned rowCount_ = 0;
    void prepareMass();
    Math::Vector3df rotationError(const JointState& s) const;
    void addRow(const Math::Vector3df& n, float error, bool angular,
                const JointState& s, float biasScale);
};

class DistanceJoint final : public Joint {
public:
    DistanceJoint(JointId id, const DistanceJointParams& p)
        : Joint(id, JointType::Distance, p, p.anchorA, p.anchorB, {0,1,0}, p.distance) {}
};
class BallJoint final : public Joint {
public:
    BallJoint(JointId id, const BallJointParams& p)
        : Joint(id, JointType::Ball, p, p.anchor, p.anchor) {}
};
class HingeJoint final : public Joint {
public:
    HingeJoint(JointId id, const HingeJointParams& p)
        : Joint(id, JointType::Hinge, p, p.anchor, p.anchor, glm::normalize(p.axis)) {}
};
class FixedJoint final : public Joint {
public:
    FixedJoint(JointId id, const FixedJointParams& p)
        : Joint(id, JointType::Fixed, p, p.anchor, p.anchor) {}
};

} // namespace Phantom::Physics
