#pragma once

#include <memory>
#include <vector>
#include "CGLib/Math/Core/Vector3d.h"
#include "CGLib/Util/UnCopyable.h"
#include "SoftMesh.h"
#include "../Common/IConstraint.h"
#include "../Collision/ISoftCollider.h"
#include "SelfCollision.h"

namespace Phantom {
namespace Physics {

class XPBDSolver : private UnCopyable {
public:
    struct Params {
        float           timeStep      = 0.016f;
        int             numSubsteps   = 10;
        int             numIterations = 5;
        float           damping       = 0.99f;
        Math::Vector3df gravity       = { 0.f, -9.8f, 0.f };
        Math::Vector3df wind          = {};
        // Air: pushes each triangle along its normal towards the air's velocity. 0 drag = no air.
        Math::Vector3df airVelocity   = {};
        float           airDrag       = 0.f;   // 1/s

        // サブステップあたりの最大移動量（0 = 無効）。粒子が速いと、薄いコライダー（三角形メッシュは
        // 内側が無く margin の殻だけで受ける）をすり抜けるので、最大速度から必要なサブステップ数を
        // 見積もって numSubsteps を増やす（上限 maxSubsteps）。
        float           maxDisplacement = 0.f;
        int             maxSubsteps     = 200;

        bool            selfCollisionEnabled   = false;
        float           selfCollisionThickness = 0.02f;
        float           selfCollisionCellSize  = 0.1f;
        bool            selfCollisionSkipRestNeighbors = false;  // see SelfCollision::Params::rest
    };

    void   setMesh(SoftMesh* mesh);
    void   addConstraint(std::unique_ptr<IConstraint> c);
    void   addCollider(ISoftCollider* c);
    void   clearConstraints();
    void   clearColliders() { colliders_.clear(); }
    size_t getConstraintCount() const { return constraints_.size(); }

    Params&       params()       { return params_; }
    const Params& params() const { return params_; }

    void step();
    void reset();

private:
    SoftMesh*                                   mesh_     = nullptr;
    Params                                      params_;
    std::vector<std::unique_ptr<IConstraint>>   constraints_;
    std::vector<ISoftCollider*>                 colliders_;
    std::vector<Math::Vector3df>                restPositions_;
    SelfCollision                               selfCollision_;

    int  requiredSubsteps() const;
    void applyExternalForces(float dt);
    void applyAir(float dt);
    void predictPositions(float dt);
    void projectConstraints(float dt);
    void updateVelocities(float dt);
    void resolveCollisions();
    void resolveSelfCollision();
};

} // namespace Physics
} // namespace Phantom
