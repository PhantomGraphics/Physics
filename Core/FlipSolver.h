#pragma once

#include "StableFluidsSolver.h"

#include <cstdint>
#include <span>
#include <vector>

namespace Phantom::Physics {

enum class FlipScene { Empty, StillWater, DamBreak };

struct FlipSettings {
    int nx = 128;
    int ny = 64;
    double cellSize = 1.0 / 64.0;
    double timeStep = 1.0 / 60.0;
    double gravity = 9.81;
    double density = 1000.0;
    double flipRatio = 0.95;
    int maxSubsteps = 128;
    int maxPressureIterations = 1000;
};

struct FlipParticle {
    std::uint64_t id;
    Math::Vector2dd position;
    Math::Vector2dd velocity;
};

struct FlipStats {
    std::uint64_t completedSteps = 0;
    int substeps = 0;
    int pressureIterations = 0;
    int wallCorrections = 0;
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
    Math::Vector2dd center{0.0};
    bool projectionConverged = true;
};

struct FlipTiming {
    double transferMs = 0.0;
    double projectionMs = 0.0;
    double extrapolationMs = 0.0;
    double movementMs = 0.0;
};

class FlipSolver {
public:
    bool initialize(const FlipSettings& settings, FlipScene scene = FlipScene::DamBreak);
    void reset(FlipScene scene);
    bool setFlipRatio(double ratio);
    /// Uses the configured output interval, or resumes the pending part of that interval.
    bool step(FlipTiming* timing = nullptr);
    /// Replaces the initial particle state and resets the clock.
    bool setParticles(std::span<const FlipParticle> particles);

    const FlipSettings& settings() const { return settings_; }
    const FlipStats& stats() const { return stats_; }
    std::span<const FlipParticle> particles() const { return particles_; }
    std::span<const std::uint8_t> liquid() const { return liquid_; }
    const StableFluidsGrid2d& u() const { return u_.value; }
    const StableFluidsGrid2d& v() const { return v_.value; }
    /// Pressure impulse q = dt*p/rho [m^2/s].
    const StableFluidsGrid2d& pressure() const { return pressure_; }
    double particleMass() const;
    double totalMass() const { return particleMass() * particles_.size(); }

private:
    struct FaceField {
        StableFluidsGrid2d value;
        StableFluidsGrid2d delta;
        std::vector<double> weight;
        std::vector<int> layer;
        bool horizontal = false;

        void initialize(int nx, int ny, double h, bool x);
        bool wall(int i, int j) const;
        bool touchesLiquid(int i, int j, std::span<const std::uint8_t> liquid, int nx) const;
        void transfer(std::span<const FlipParticle> particles, std::span<const std::uint8_t> liquid, int nx);
        void extrapolate(std::span<const std::uint8_t> liquid, int nx, int ny);
    };

    void clearFields();
    void measure();
    void classify();
    bool project(double dt);
    void moveParticles(double dt);
    Math::Vector2dd sampleVelocity(const Math::Vector2dd& p) const;

    FlipSettings settings_;
    FlipStats stats_;
    FaceField u_, v_;
    StableFluidsGrid2d pressure_;
    std::vector<FlipParticle> particles_;
    std::vector<std::uint8_t> liquid_;
    std::vector<int> active_;
    std::vector<double> diagonal_, rhs_, residual_, direction_, product_;
    bool initialized_ = false;
};

}
