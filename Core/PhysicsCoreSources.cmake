# Sources of PhysicsCore, listed explicitly per field. Shared by Physics/CMakeLists.txt and the
# standalone path of examples/CMakeLists.txt. Add new .cpp files here: nothing globs Core/.
set(PHYSICS_CORE_SOURCES
    # Common/
    ${CMAKE_CURRENT_LIST_DIR}/Common/DistanceConstraint.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Common/OpenMPRuntimeTuning.cpp
    # Fluid/
    ${CMAKE_CURRENT_LIST_DIR}/Fluid/AnisotropicKernel.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Fluid/DFSPHFluid.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Fluid/DFSPHParticle.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Fluid/DFSPHSolver.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Fluid/FlipSolver.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Fluid/FlipSolver3d.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Fluid/PBSPHFluid.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Fluid/PBSPHParticle.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Fluid/PBSPHSolver.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Fluid/SPHKernel.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Fluid/SPHSurfaceParticle.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Fluid/SPHVolumeConverter.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Fluid/StableFluidsSolver.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Fluid/StableFluidsSolver3d.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Fluid/StableFluidsTransport.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Fluid/WCSPHFluid.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Fluid/WCSPHParticle.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Fluid/WCSPHSolver.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Fluid/WPCA.cpp
    # Boundary/
    ${CMAKE_CURRENT_LIST_DIR}/Boundary/BoundaryPsi.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Boundary/CylinderBoundary.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Boundary/DMBoundary.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Boundary/MeshBoundaryShape.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Boundary/OctreeBoundary.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Boundary/PlaneBoundary.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Boundary/PlateBoundary.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Boundary/RigidBoundary.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Boundary/RigidBoundaryParticles.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Boundary/SVBoundary.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Boundary/SoftBoundaryParticles.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Boundary/SphereBoundary.cpp
    # Collision/
    ${CMAKE_CURRENT_LIST_DIR}/Collision/BroadPhase.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Collision/ContactGeometry.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Collision/ConvexHullShape.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Collision/ICollisionShape.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Collision/NarrowPhase.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Collision/PlaneCollider.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Collision/PolyhedronCollision.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Collision/RigidBodyCollider.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Collision/SphereCollider.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Collision/TriangleMeshShape.cpp
    # RigidBody/
    ${CMAKE_CURRENT_LIST_DIR}/RigidBody/Joint.cpp
    ${CMAKE_CURRENT_LIST_DIR}/RigidBody/RigidBody.cpp
    ${CMAKE_CURRENT_LIST_DIR}/RigidBody/RigidBodySolver.cpp
    # SoftBody/
    ${CMAKE_CURRENT_LIST_DIR}/SoftBody/BendConstraint.cpp
    ${CMAKE_CURRENT_LIST_DIR}/SoftBody/ClothBody.cpp
    ${CMAKE_CURRENT_LIST_DIR}/SoftBody/CrossBodyCollision.cpp
    ${CMAKE_CURRENT_LIST_DIR}/SoftBody/JellyBody.cpp
    ${CMAKE_CURRENT_LIST_DIR}/SoftBody/MeshClothBody.cpp
    ${CMAKE_CURRENT_LIST_DIR}/SoftBody/PressureConstraint.cpp
    ${CMAKE_CURRENT_LIST_DIR}/SoftBody/RopeBody.cpp
    ${CMAKE_CURRENT_LIST_DIR}/SoftBody/SelfCollision.cpp
    ${CMAKE_CURRENT_LIST_DIR}/SoftBody/ShapeMatchingConstraint.cpp
    ${CMAKE_CURRENT_LIST_DIR}/SoftBody/SoftBodySolver.cpp
    ${CMAKE_CURRENT_LIST_DIR}/SoftBody/SoftMesh.cpp
    ${CMAKE_CURRENT_LIST_DIR}/SoftBody/TetMeshSoftBody.cpp
    ${CMAKE_CURRENT_LIST_DIR}/SoftBody/VolumeConstraint.cpp
    ${CMAKE_CURRENT_LIST_DIR}/SoftBody/XPBDSolver.cpp
    # Hair/
    ${CMAKE_CURRENT_LIST_DIR}/Hair/HairCollision.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Hair/HairFollowers.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Hair/HairGenerator.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Hair/HairMeshGenerator.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Hair/HairRibbon.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Hair/HairSolver.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Hair/HairStrands.cpp
    # Flame/
    ${CMAKE_CURRENT_LIST_DIR}/Flame/CombustibleBody.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Flame/FlameFluid.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Flame/FlameParticle.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Flame/FlameSolidCoupler.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Flame/FlameSolver.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Flame/FlameStats.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Flame/SolidCombustionSolver.cpp
    # Cloud/
    ${CMAKE_CURRENT_LIST_DIR}/Cloud/CloudDensity.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Cloud/CloudParticleSoA.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Cloud/CloudSolver.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Cloud/CloudThermodynamics.cpp
    # Coupling/
    ${CMAKE_CURRENT_LIST_DIR}/Coupling/PhysicsSolver.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Coupling/RigidFluidSolver.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Coupling/RigidSoftSolver.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Coupling/SoftFluidSolver.cpp
)
