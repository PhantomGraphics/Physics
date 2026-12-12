#pragma once

#include "RigidBody.h"
#include "CollisionPair.h"
#include "CGLib/Util/UnCopyable.h"

#include <vector>
#include <utility>
#include <map>
#include <optional>

namespace Phantom {
namespace Physics {

class RigidBodySolver : private UnCopyable {
public:
    struct ContactMaterial { float restitution, friction, rollingResistance; };
    // Overrides are symmetric, non-owning configuration; reset preserves them, clearBodies removes them.
    bool setContactMaterial(const RigidBody* a, const RigidBody* b, ContactMaterial material);
    bool clearContactMaterial(const RigidBody* a, const RigidBody* b);
    void clearContactMaterials() { pairMaterials_.clear(); }
    // Both pointers must name live bodies (normally registered in this solver).
    ContactMaterial getContactMaterial(const RigidBody* a, const RigidBody* b) const;
    enum class ContactEventKind { Begin, End };
    // Body indices refer to getBodies(); valid until clearBodies().
    struct ContactEvent { int bodyA, bodyB; ContactEventKind kind; bool trigger; };
    const std::vector<ContactEvent>& getContactEvents() const { return events_; }
    // Reset / restore starts a new contact history, without synthetic End events.
    void clearContactHistory() { activePairs_.clear(); events_.clear(); contacts_.clear(); }
    struct Params {
        Math::Vector3df gravity          = { 0.f, -9.8f, 0.f };
        int             solverIterations = 10;
        float           baumgarteBeta    = 0.2f;
        float           slop             = 0.005f;
        // The step is split into this many equal sub-steps (collision detection + contact solve each).
        // 1 = a single step (default). Raise it so fast bodies cannot cross thin colliders within one step.
        int             substeps         = 1;
    };

    float timeStep = 0.016f;

    /** @brief Registers a rigid body. Non-owning; caller must keep it alive. */
    void addBody(RigidBody* body) { bodies_.push_back(body); }

    /** @brief Removes all registered bodies/contacts/snapshots (does not delete the bodies; caller owns them). */
    void clearBodies();

    /** @deprecated Alias for clearBodies() (kept for source compatibility). */
    void clear() { clearBodies(); }

    void saveSnapshot();

    Params&       params()       { return params_; }
    const Params& params() const { return params_; }

    bool isRunning() const  { return running_; }
    void setRunning(bool v) { running_ = v; }

    /** @brief Advances one step if isRunning(), no-op otherwise (interactive Play/Pause). */
    void step();

    /**
     * @brief Advances exactly one step regardless of isRunning() -- for a
     * scenario/manual-driven "Step" command, so it doesn't depend on the
     * Play/Pause state (and doesn't require flipping isRunning(), which
     * would also make the interactive per-frame loop advance the sim).
     */
    void stepUnconditional();

    void reset();

    const std::vector<RigidBody*>&                    getBodies()   const { return bodies_; }
    const std::vector<ContactManifold>&               getContacts() const { return contacts_; }

private:
    Params                        params_;
    bool                          running_ = false;
    std::vector<RigidBody*>       bodies_;
    std::vector<ContactManifold>  contacts_;
    std::map<std::pair<int, int>, bool> activePairs_;
    std::vector<ContactEvent> events_;
    std::map<std::pair<int, int>, ContactMaterial> pairMaterials_;
    std::optional<std::pair<int, int>> bodyPair(const RigidBody* a, const RigidBody* b) const;

    struct BodySnapshot {
        Math::Vector3df  position;
        Math::Quaternion orientation;
        Math::Vector3df  linearVelocity;
        Math::Vector3df  angularVelocity;
    };
    std::vector<BodySnapshot> snapshots_;

    void stepOnce(float dt);
    void applyGravity(float dt);
    void broadPhase(std::vector<std::pair<int, int>>& pairs);
    void narrowPhase(const std::vector<std::pair<int, int>>& pairs);
    void prepareContacts();
    void solveContacts(float dt);
    void integratePositions(float dt);
    void updateInertias();
};

} // namespace Physics
} // namespace Phantom
