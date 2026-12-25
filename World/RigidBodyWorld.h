#pragma once

#include "Physics/Core/RigidBody/RigidBody.h"
#include "Physics/Core/RigidBody/RigidBodySolver.h"
#include "Physics/Core/Coupling/PhysicsSolver.h"
#include "Physics/Core/Collision/ICollisionShape.h"
#include "Physics/World/SceneComponent.h"
#include <glm/glm.hpp>
#include <memory>
#include <string>
#include <vector>
#include <unordered_set>

namespace Phantom {

enum class ScenePreset {
    SphereDrop,
    BoxDrop,
    Stacking,
    NewtonsCradle,
    Billiards,
    SphereBoxCollision,
    Custom,
};

class RigidBodyWorld {
public:
    // solver must outlive this RigidBodyWorld (typically owned by the same FluidWorld that
    // constructs this). Rigid-Fluid coupling (internal design notes) reaches
    // solver.rigidFluidSolver() directly from FluidWorld rather than through this class -- see
    // its class doc.
    explicit RigidBodyWorld(Physics::PhysicsSolver& solver);

    // Registers one SceneComponent per rigid body (including the preset floor)
    // into the shared registry, keeping ids stable for a body's lifetime.
    // Optional -- if never called, component tracking is simply disabled.
    void setComponentRegistry(SceneComponentRegistry* registry);

    void setPreset(ScenePreset preset);

    // Removes every rigid body (including any preset floor) and re-snapshots the
    // now-empty solver so reset() keeps it empty. Unlike setPreset(Custom), this
    // leaves no floor behind. Used by FluidApp's "New" scene.
    void clear();

    void reset();
    void step();

    /** @brief Advances one step regardless of isRunning() (see RigidBodyWorld::stepUnconditional()). */
    void stepForced();
    // Stable handles, independent of collection indices and allocator reuse.
    uint64_t bodyId(std::size_t index) const { return index<bodyIds_.size()?bodyIds_[index]:0; }
    Physics::RigidBody* findBody(uint64_t id) const;
    void setExternalClock(std::function<void()> step) { externalStep_=std::move(step); }
    void setCombustibleRepresentation(uint64_t id, bool enabled) {
        if(enabled) combustibleIds_.insert(id); else combustibleIds_.erase(id);
    }
    bool hasCombustibleRepresentation(const Physics::RigidBody* body) const;
    bool hasExternalClock() const { return static_cast<bool>(externalStep_); }

    bool isRunning() const  { return physicsSolver_.rigidSolver().isRunning(); }
    void setRunning(bool v) { physicsSolver_.rigidSolver().setRunning(v); }

    ScenePreset currentPreset() const { return preset_; }

    Physics::RigidBody* addSphere(const Math::Vector3df& pos, float radius, float mass,
                                  float restitution = 0.3f, float friction = 0.5f,
                                  const Math::Vector3df& vel = {});
    Physics::RigidBody* addBox(const Math::Vector3df& pos, const Math::Vector3df& halfExtents,
                               float mass,
                               float restitution = 0.3f, float friction = 0.5f,
                               const Math::Quaternion& orient = {1,0,0,0},
                               const Math::Vector3df& vel = {});
    void addFloor(float y = 0.f);

    const Physics::RigidBodySolver& getWorld() const { return physicsSolver_.rigidSolver(); }
    Physics::RigidBodySolver&       getWorld()       { return physicsSolver_.rigidSolver(); }

    struct WireData {
        std::vector<float>    positions;
        std::vector<float>    colors;
        std::vector<uint32_t> indices;
    };
    WireData buildWireData(bool includeBodies = true) const;
    bool jointsVisible() const { return jointsVisible_; }
    void setJointsVisible(bool visible) { jointsVisible_ = visible; }

private:
    bool jointsVisible_ = true;
    Physics::PhysicsSolver& physicsSolver_;
    ScenePreset              preset_ = ScenePreset::SphereDrop;

    // RigidBodySolver only holds non-owning pointers (see Physics/Core/RigidBody/RigidBodySolver.h);
    // this world owns every RigidBody it creates, and (since each body owns its shape
    // 1:1 and no shape is ever shared between bodies) the ICollisionShape backing its
    // RigidBody::shape pointer too.
    std::vector<std::unique_ptr<Physics::RigidBody>>       bodies_;
    std::vector<uint64_t> bodyIds_;
    std::unordered_set<uint64_t> combustibleIds_;
    uint64_t nextBodyId_=1;
    std::function<void()> externalStep_;
    std::vector<std::unique_ptr<Physics::ICollisionShape>> shapes_;

    void buildPreset();

    // Scene-object tracking (non-owning registry pointer).
    SceneComponentRegistry* componentRegistry_ = nullptr;
    std::vector<int>        componentIds_;
    void        syncComponents();
    void        clearComponents();
    std::string describeBody(std::size_t index) const;

    static void emitVertex(WireData& wd, const glm::vec3& p, const glm::vec4& c);
    static void buildSphereWire(WireData& wd, const glm::vec3& center, float radius, const glm::vec4& c);
    static void buildBoxWire(WireData& wd, const Physics::BoxShape& shape,
                             const Math::Vector3df& pos, const Math::Quaternion& orient,
                             const glm::vec4& c);
    static void buildFloorWire(WireData& wd, float y);
};

} // namespace Phantom
