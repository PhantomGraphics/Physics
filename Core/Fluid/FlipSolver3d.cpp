#include "FlipSolver3d.h"
#include "MacGrid3dTraversal.h"
#include "MacPressurePcg.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <numeric>

namespace Phantom::Physics {
namespace {
using Math::Vector3dd;
using Detail::forCells;
using Detail::forNeighbors;

bool finite(const Vector3dd& v)
{
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

double speed(const Vector3dd& v)
{
    return std::hypot(v.x, v.y, v.z);
}

glm::ivec3 coordinates(glm::ivec3 size, std::size_t index)
{
    return {index % size.x, (index / size.x) % size.y, index / size.x / size.y};
}
}

void FlipSolver3d::FaceField::initialize(glm::ivec3 size, double h, int component)
{
    axis = component;
    ++size[axis];
    Vector3dd offset(0.5);
    offset[axis] = 0.0;
    value = StableFluidsGrid3d(size, h, offset);
    delta = value;
    weight.resize(value.values_.size());
    layer.resize(value.values_.size());
}

bool FlipSolver3d::FaceField::touchesLiquid(glm::ivec3 cell, const FlipSolver3d& solver) const
{
    auto lower = cell;
    --lower[axis];
    return solver.liquid_[solver.pressure_.index(cell)] ||
        solver.liquid_[solver.pressure_.index(lower)];
}

void FlipSolver3d::FaceField::transfer(const FlipSolver3d& solver)
{
    auto& momentum = delta.values_;
    std::ranges::fill(momentum, 0.0);
    std::ranges::fill(weight, 0.0);
    for (const auto& particle : solver.particles_) {
        const auto p = glm::clamp(particle.position / value.cellSize_ - value.offset_,
            Vector3dd(0.0), Vector3dd(value.size_ - 1));
        const glm::ivec3 low(p);
        const auto high = glm::min(low + 1, value.size_ - 1);
        const auto fraction = p - Vector3dd(low);
        forCells(glm::ivec3(2), [&](glm::ivec3 corner, std::size_t) {
            const glm::ivec3 cell(corner.x ? high.x : low.x,
                corner.y ? high.y : low.y, corner.z ? high.z : low.z);
            const double w = (corner.x ? fraction.x : 1.0 - fraction.x) *
                (corner.y ? fraction.y : 1.0 - fraction.y) *
                (corner.z ? fraction.z : 1.0 - fraction.z);
            const auto face = value.index(cell);
            momentum[face] += w * particle.velocity[axis];
            weight[face] += w;
        });
    }
    forCells(value.size_, [&](glm::ivec3 cell, std::size_t face) {
        double velocity = 0.0;
        if (!value.isWall(cell)) {
            if (weight[face] > 0.0) {
                velocity = momentum[face] / weight[face];
            } else if (touchesLiquid(cell, solver)) {
                // Supply an old velocity for liquid faces missed by the particle stencil.
                int count = 0;
                forNeighbors(value.size_, cell, face, [&](std::size_t neighbor) {
                    if (weight[neighbor] <= 0.0 || value.isWall(coordinates(value.size_, neighbor))) return;
                    velocity += momentum[neighbor] / weight[neighbor];
                    ++count;
                });
                if (count > 0) velocity /= count;
            }
        }
        value.values_[face] = velocity;
    });
    momentum = value.values_;
}

void FlipSolver3d::FaceField::extrapolate(const FlipSolver3d& solver)
{
    forCells(value.size_, [&](glm::ivec3 cell, std::size_t face) {
        if (value.isWall(cell)) {
            layer[face] = -2;
        } else if (touchesLiquid(cell, solver)) {
            layer[face] = 0;
            delta.values_[face] = value.values_[face] - delta.values_[face];
            return;
        } else {
            layer[face] = -1;
        }
        value.values_[face] = delta.values_[face] = 0.0;
    });
    // A trilinear stencil reaches up to three face-neighbor layers from a liquid cell.
    for (int distance = 1; distance <= 3; ++distance) {
        forCells(value.size_, [&](glm::ivec3 cell, std::size_t face) {
            if (layer[face] != -1) return;
            double sum = 0.0;
            double change = 0.0;
            int count = 0;
            forNeighbors(value.size_, cell, face, [&](std::size_t neighbor) {
                if (layer[neighbor] != distance - 1) return;
                sum += value.values_[neighbor];
                change += delta.values_[neighbor];
                ++count;
            });
            if (count == 0) return;
            layer[face] = distance;
            value.values_[face] = sum / count;
            delta.values_[face] = change / count;
        });
    }
}

bool FlipSolver3d::initialize(const FlipSettings3d& settings, FlipScene scene)
{
    constexpr int maxAxis = 256;
    constexpr std::size_t maxCells = 256 * 128 * 128;
    const glm::ivec3 size(settings.nx, settings.ny, settings.nz);
    const double h = settings.cellSize;
    const auto positive = [](double v) { return std::isfinite(v) && v > 0.0; };
    if (glm::any(glm::lessThan(size, glm::ivec3(1))) ||
        glm::any(glm::greaterThan(size, glm::ivec3(maxAxis))) ||
        static_cast<std::size_t>(size.x) * size.y * size.z > maxCells ||
        !positive(h) || !positive(h * 0.5) || !finite(Vector3dd(size) * h) ||
        !positive(settings.timeStep) || !positive(settings.density) ||
        !positive(((settings.density * h) * h) * (h / 8.0)) ||
        !std::isfinite(settings.gravity) || settings.gravity < 0.0 ||
        !(settings.flipRatio >= 0.0 && settings.flipRatio <= 1.0) ||
        settings.maxSubsteps < 1 || settings.maxPressureIterations < 1) return false;

    settings_ = settings;
    for (int axis = 0; axis < 3; ++axis) faces_[axis].initialize(size, h, axis);
    pressure_ = StableFluidsGrid3d(size, h, Vector3dd(0.5));
    const auto count = pressure_.values_.size();
    liquid_.resize(count);
    diagonal_.resize(count);
    rhs_.resize(count);
    residual_.resize(count);
    direction_.resize(count);
    product_.resize(count);
    active_.reserve(count);
    reset(scene);
    return true;
}

void FlipSolver3d::reset(FlipScene scene)
{
    if (liquid_.empty()) return;
    particles_.clear();
    glm::ivec3 fill(0);
    if (scene == FlipScene::StillWater) {
        fill = {settings_.nx, std::max(1, settings_.ny / 2), settings_.nz};
    } else if (scene == FlipScene::DamBreak) {
        fill = {std::max(1, settings_.nx / 4), std::max(1, settings_.ny * 3 / 4), settings_.nz};
    }
    forCells(fill * 2, [&](glm::ivec3 sample, std::size_t id) {
        const auto position = (Vector3dd(sample) * 0.5 + 0.25) * settings_.cellSize;
        particles_.push_back({id, position, Vector3dd(0.0)});
    });
    clearFields();
}

bool FlipSolver3d::setFlipRatio(double ratio)
{
    if (!(ratio >= 0.0 && ratio <= 1.0)) return false;
    settings_.flipRatio = ratio;
    return true;
}

bool FlipSolver3d::setParticles(std::span<const FlipParticle3d> particles)
{
    if (liquid_.empty()) return false;
    const auto upper = Vector3dd(pressure_.size_) * settings_.cellSize;
    for (const auto& particle : particles) {
        if (!finite(particle.position) || !std::isfinite(speed(particle.velocity)) ||
            glm::any(glm::lessThan(particle.position, Vector3dd(0.0))) ||
            glm::any(glm::greaterThanEqual(particle.position, upper))) return false;
    }
    std::vector<FlipParticle3d> copy(particles.begin(), particles.end());
    particles_.swap(copy);
    clearFields();
    return true;
}

void FlipSolver3d::clearFields()
{
    for (auto& face : faces_) std::ranges::fill(face.value.values_, 0.0);
    std::ranges::fill(pressure_.values_, 0.0);
    stats_ = {};
    measure();
}

double FlipSolver3d::particleMass() const
{
    const double h = settings_.cellSize;
    return ((settings_.density * h) * h) * (h / 8.0);
}

void FlipSolver3d::classify()
{
    std::ranges::fill(liquid_, 0);
    for (const auto& particle : particles_) {
        const auto cell = glm::min(glm::ivec3(particle.position / settings_.cellSize), pressure_.size_ - 1);
        liquid_[pressure_.index(cell)] = 1;
    }
}

void FlipSolver3d::measure()
{
    classify();
    stats_.occupiedCells = std::accumulate(liquid_.begin(), liquid_.end(), 0);
    stats_.center = Vector3dd(0.0);
    stats_.maxSpeed = stats_.frontX = stats_.kineticEnergy = stats_.potentialEnergy = 0.0;
    const double mass = particleMass();
    for (const auto& particle : particles_) {
        const double s = speed(particle.velocity);
        stats_.maxSpeed = std::max(stats_.maxSpeed, s);
        stats_.frontX = std::max(stats_.frontX, particle.position.x);
        stats_.center += particle.position / static_cast<double>(particles_.size());
        stats_.kineticEnergy += 0.5 * mass * s * s;
        stats_.potentialEnergy += mass * settings_.gravity * particle.position.y;
    }
}

void FlipSolver3d::transfer()
{
    for (auto& face : faces_) face.transfer(*this);
}

bool FlipSolver3d::project(double dt)
{
    const auto size = pressure_.size_;
    const double h = settings_.cellSize;
    auto& q = pressure_.values_;
    std::ranges::fill(q, 0.0);
    active_.clear();
    const auto divergence = [&](glm::ivec3 cell) {
        double flux = 0.0;
        for (int axis = 0; axis < 3; ++axis) {
            const auto& field = faces_[axis].value;
            auto upper = cell;
            ++upper[axis];
            flux += field.values_[field.index(upper)] - field.values_[field.index(cell)];
        }
        return flux / h;
    };
    forCells(size, [&](glm::ivec3 cell, std::size_t index) {
        auto& vertical = faces_[1];
        if (cell.y > 0 && vertical.touchesLiquid(cell, *this)) {
            vertical.value.values_[vertical.value.index(cell)] -= dt * settings_.gravity;
        }
        if (!liquid_[index]) return;
        active_.push_back(index);
        int degree = 0;
        // Air contributes to the diagonal with zero pressure. Solid walls omit the neighbor.
        forNeighbors(size, cell, index, [&](std::size_t) { ++degree; });
        diagonal_[index] = degree;
    });
    if (active_.empty()) return true;
    const auto count = static_cast<double>(active_.size());
    double sum = 0.0;
    double squared = 0.0;
    for (const auto cell : active_) {
        rhs_[cell] = -divergence(coordinates(size, cell));
        sum += rhs_[cell] / count;
        squared += rhs_[cell] * (rhs_[cell] / count);
    }
    const double before = std::sqrt(squared);
    if (!std::isfinite(before)) return false;
    const bool closed = active_.size() == liquid_.size();
    const double mean = closed ? sum : 0.0;
    const auto liquidNeighbors = [&](std::size_t index, auto visit) {
        forNeighbors(size, coordinates(size, index), index, [&](std::size_t neighbor) {
            if (liquid_[neighbor]) visit(neighbor);
        });
    };
    const auto apply = [&](const auto& x, std::size_t index) {
        double value = diagonal_[index] * x[index];
        liquidNeighbors(index, [&](std::size_t neighbor) { value -= x[neighbor]; });
        return value;
    };
    const double tolerance = std::max(1e-9, before * 1e-5);
    for (const auto cell : active_) {
        rhs_[cell] -= mean;
        residual_[cell] = rhs_[cell];
    }
    const auto trueResidual = [&] {
        double norm = 0.0;
        for (const auto cell : active_) {
            residual_[cell] = rhs_[cell] - apply(q, cell);
            norm += residual_[cell] * (residual_[cell] / count);
        }
        return std::sqrt(norm);
    };
    const auto precondition = [&](const auto& input, auto& work) {
        for (const auto cell : active_) {
            double value = input[cell];
            liquidNeighbors(cell, [&](std::size_t neighbor) {
                if (neighbor < cell) value += work[neighbor];
            });
            work[cell] = value / diagonal_[cell];
        }
        double average = 0.0;
        for (auto it = active_.rbegin(); it != active_.rend(); ++it) {
            const auto cell = *it;
            double upper = 0.0;
            liquidNeighbors(cell, [&](std::size_t neighbor) {
                if (neighbor > cell) upper += work[neighbor];
            });
            work[cell] += upper / diagonal_[cell];
            average += work[cell] / count;
        }
        if (closed) for (const auto cell : active_) work[cell] -= average;
    };
    const auto multiply = [&](const auto& input, auto& output) {
        for (const auto cell : active_) output[cell] = apply(input, cell);
    };
    int iterations = 0;
    double error = closed ? trueResidual() : before;
    const bool solved = Detail::solveMacPressurePcg(active_, q, residual_, direction_, product_,
        error, iterations, settings_.maxPressureIterations, multiply, precondition,
        [&](double norm) { return std::sqrt(norm / count); },
        [&](double value) { return value <= tolerance; }, trueResidual);
    stats_.divergenceBefore = std::max(stats_.divergenceBefore, before);
    stats_.pressureResidual = std::max(stats_.pressureResidual, error);
    stats_.pressureIterations += iterations;
    if (!solved || !(error <= tolerance)) return false;

    // The unit-spacing system solves for q/h^2. Convert the face gradient to velocity units.
    forCells(size, [&](glm::ivec3 cell, std::size_t index) {
        for (int axis = 0; axis < 3; ++axis) {
            if (cell[axis] == 0) continue;
            auto lower = cell;
            --lower[axis];
            auto& field = faces_[axis].value;
            field.values_[field.index(cell)] -= (q[index] - q[pressure_.index(lower)]) * h;
        }
    });
    const double gauge = closed ? std::accumulate(q.begin(), q.end(), 0.0) / count : 0.0;
    for (const auto cell : active_) {
        q[cell] = ((q[cell] - gauge) * h) * h;
        if (!std::isfinite(q[cell])) return false;
    }
    squared = 0.0;
    for (const auto cell : active_) {
        const double value = divergence(coordinates(size, cell));
        squared += value * (value / count);
    }
    const double after = std::sqrt(squared);
    stats_.divergenceAfter = std::max(stats_.divergenceAfter, after);
    return std::isfinite(after) && after <= (before > 1e-5 ? before * 0.01 : 1e-7);
}

Math::Vector3dd FlipSolver3d::sampleVelocity(const Vector3dd& p) const
{
    return {u().sample(p), v().sample(p), w().sample(p)};
}

bool FlipSolver3d::moveParticles(double dt)
{
    const auto upper = Vector3dd(pressure_.size_) * settings_.cellSize;
    nextParticles_ = particles_;
    std::uint64_t corrections = 0;
    for (auto& particle : nextParticles_) {
        const auto p = particle.position;
        const auto pic = sampleVelocity(p);
        for (int axis = 0; axis < 3; ++axis) {
            const double flip = particle.velocity[axis] + faces_[axis].delta.sample(p);
            particle.velocity[axis] = std::lerp(pic[axis], flip, settings_.flipRatio);
        }
        const auto midpoint = glm::clamp(p + pic * (0.5 * dt), Vector3dd(0.0), upper);
        particle.position += sampleVelocity(midpoint) * dt;
        if (!finite(particle.position) || !std::isfinite(speed(particle.velocity))) return false;
        for (int axis = 0; axis < 3; ++axis) {
            if (particle.position[axis] < 0.0) {
                particle.position[axis] = 0.0;
                particle.velocity[axis] = std::max(0.0, particle.velocity[axis]);
                ++corrections;
            } else if (particle.position[axis] >= upper[axis]) {
                particle.position[axis] = std::nextafter(upper[axis], 0.0);
                particle.velocity[axis] = std::min(0.0, particle.velocity[axis]);
                ++corrections;
            }
        }
    }
    particles_.swap(nextParticles_);
    stats_.wallCorrections += corrections;
    return true;
}

bool FlipSolver3d::step(FlipTiming* timing)
{
    if (liquid_.empty() || stats_.completedSteps == std::numeric_limits<std::uint64_t>::max()) return false;
    using Clock = std::chrono::steady_clock;
    const auto measurePhase = [&](double FlipTiming::*field, auto operation) {
        const auto start = timing ? Clock::now() : Clock::time_point{};
        operation();
        if (timing) timing->*field += std::chrono::duration<double, std::milli>(Clock::now() - start).count();
    };
    if (timing) *timing = {};
    double remaining = stats_.unprocessedTime > 0.0 ? stats_.unprocessedTime : settings_.timeStep;
    stats_.substeps = 0;
    stats_.pressureIterations = stats_.wallCorrections = 0;
    stats_.divergenceBefore = stats_.divergenceAfter = stats_.pressureResidual = 0.0;
    stats_.projectionConverged = true;
    const double maxTravel = settings_.cellSize * 0.5;
    while (remaining > 0.0 && stats_.substeps < settings_.maxSubsteps) {
        if (particles_.empty()) {
            if (!std::isfinite(stats_.time + remaining)) break;
            stats_.time += remaining;
            remaining = 0.0;
            break;
        }
        measurePhase(&FlipTiming::transferMs, [&] { transfer(); });
        const double halfSpeed = stats_.maxSpeed * 0.5;
        const double estimate = halfSpeed + std::hypot(halfSpeed, std::sqrt(settings_.gravity) * std::sqrt(maxTravel));
        double dt = estimate > 0.0 ? std::min(remaining, maxTravel / estimate) : remaining;
        bool advanced = false;
        while (dt > 0.0 && remaining - dt < remaining && std::isfinite(stats_.time + dt)) {
            measurePhase(&FlipTiming::projectionMs, [&] { stats_.projectionConverged = project(dt); });
            if (!stats_.projectionConverged) break;
            measurePhase(&FlipTiming::extrapolationMs, [&] {
                for (auto& face : faces_) face.extrapolate(*this);
            });
            Vector3dd maximum(0.0);
            for (int axis = 0; axis < 3; ++axis) {
                for (double value : faces_[axis].value.values_) {
                    maximum[axis] = std::isfinite(value)
                        ? std::max(maximum[axis], std::abs(value))
                        : std::numeric_limits<double>::infinity();
                }
            }
            const double gridSpeed = speed(maximum);
            if (!std::isfinite(gridSpeed)) break;
            if (gridSpeed * dt <= maxTravel) {
                measurePhase(&FlipTiming::movementMs, [&] {
                    advanced = moveParticles(dt);
                    if (advanced) measure();
                });
                break;
            }
            dt *= 0.5;
            measurePhase(&FlipTiming::transferMs, [&] { transfer(); });
        }
        if (!advanced) {
            transfer();
            std::ranges::fill(pressure_.values_, 0.0);
            break;
        }
        remaining -= dt;
        stats_.time += dt;
        ++stats_.substeps;
    }
    stats_.unprocessedTime = remaining;
    if (remaining != 0.0) return false;
    ++stats_.completedSteps;
    return true;
}

}
