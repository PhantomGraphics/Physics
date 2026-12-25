#pragma once

#include "FlipSolver.h"
#include "StableFluidsSolver3d.h"

namespace Phantom::Physics {

struct FlipSettings3d : FlipSettings {
    FlipSettings3d() : FlipSettings{32, 32, 1.0 / 32.0} {}
    int nz = 32;
};

struct FlipParticle3d {
    std::uint64_t id;
    Math::Vector3dd position;
    Math::Vector3dd velocity;
};

struct FlipStats3d {
    std::uint64_t completedSteps = 0;
    int substeps = 0;
    std::uint64_t pressureIterations = 0;
    std::uint64_t wallCorrections = 0;
    int occupiedCells = 0;
    double time = 0.0;
    double unprocessedTime = 0.0;
    double divergenceBefore = 0.0;
    double divergenceAfter = 0.0;
    double pressureResidual = 0.0;
    double maxSpeed = 0.0;
    double frontX = 0.0;
    double kineticEnergy = 0.0;
    double potentialEnergy = 0.0;
    Math::Vector3dd center{0.0};
    bool projectionConverged = true;
};

/// CPU PIC/FLIP liquid solver for a closed box with a free surface.
class FlipSolver3d {
public:
    bool initialize(const FlipSettings3d& settings, FlipScene scene = FlipScene::DamBreak);
    void reset(FlipScene scene);
    bool setFlipRatio(double ratio);
    /// Advances the configured interval or resumes its pending portion.
    bool step(FlipTiming* timing = nullptr);
    /// Replaces the particles and resets the clock.
    bool setParticles(std::span<const FlipParticle3d> particles);

    const FlipSettings3d& settings() const { return settings_; }
    const FlipStats3d& stats() const { return stats_; }
    std::span<const FlipParticle3d> particles() const { return particles_; }
    std::span<const std::uint8_t> liquid() const { return liquid_; }
    const StableFluidsGrid3d& u() const { return faces_[0].value; }
    const StableFluidsGrid3d& v() const { return faces_[1].value; }
    const StableFluidsGrid3d& w() const { return faces_[2].value; }
    /// Pressure impulse q = dt*p/rho [m^2/s].
    const StableFluidsGrid3d& pressure() const { return pressure_; }
    double particleMass() const;
    double totalMass() const { return particleMass() * particles_.size(); }

private:
    struct FaceField {
        StableFluidsGrid3d value;
        StableFluidsGrid3d delta;
        std::vector<double> weight;
        std::vector<int> layer;
        int axis = 0;

        void initialize(glm::ivec3 size, double h, int component);
        bool touchesLiquid(glm::ivec3 cell, const FlipSolver3d& solver) const;
        void transfer(const FlipSolver3d& solver);
        void extrapolate(const FlipSolver3d& solver);
    };

    void clearFields();
    void measure();
    void classify();
    void transfer();
    bool project(double dt);
    bool moveParticles(double dt);
    Math::Vector3dd sampleVelocity(const Math::Vector3dd& p) const;

    FlipSettings3d settings_;
    FlipStats3d stats_;
    std::array<FaceField, 3> faces_;
    StableFluidsGrid3d pressure_;
    std::vector<FlipParticle3d> particles_, nextParticles_;
    std::vector<std::uint8_t> liquid_;
    std::vector<std::size_t> active_;
    std::vector<double> diagonal_, rhs_, residual_, direction_, product_;
};

}
