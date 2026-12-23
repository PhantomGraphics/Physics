#include "FlipSolver.h"
#include "MacPressurePcg.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <numeric>

namespace Phantom::Physics {
namespace {
using Math::Vector2dd;

bool finite(const Vector2dd& v)
{
    return std::isfinite(v.x) && std::isfinite(v.y);
}

double speed(const Vector2dd& v)
{
    return std::hypot(v.x, v.y);
}

template<class Visit>
void stencil(const StableFluidsGrid2d& grid, const Vector2dd& position, Visit visit)
{
    const auto p = grid.gridCoordinates(position);
    const double x = std::clamp(p.x, 0.0, double(grid.width() - 1));
    const double y = std::clamp(p.y, 0.0, double(grid.height() - 1));
    const int i = static_cast<int>(x);
    const int j = static_cast<int>(y);
    const int right = std::min(i + 1, grid.width() - 1);
    const int top = std::min(j + 1, grid.height() - 1);
    const double fx = x - i;
    const double fy = y - j;
    const int width = grid.width();
    visit(j * width + i, (1 - fx) * (1 - fy));
    visit(j * width + right, fx * (1 - fy));
    visit(top * width + i, (1 - fx) * fy);
    visit(top * width + right, fx * fy);
}

template<class Visit>
void neighbors(int i, int j, int width, int height, Visit visit)
{
    const int cell = j * width + i;
    if (i > 0) visit(cell - 1);
    if (i + 1 < width) visit(cell + 1);
    if (j > 0) visit(cell - width);
    if (j + 1 < height) visit(cell + width);
}
}

void FlipSolver::FaceField::initialize(int nx, int ny, double h, bool x)
{
    horizontal = x;
    value = StableFluidsGrid2d(nx + x, ny + !x, h, x ? Vector2dd{0, 0.5} : Vector2dd{0.5, 0});
    delta = value;
    weight.resize(value.values_.size());
    layer.resize(value.values_.size());
}

bool FlipSolver::FaceField::wall(int i, int j) const
{
    return horizontal ? i == 0 || i + 1 == value.width() : j == 0 || j + 1 == value.height();
}

bool FlipSolver::FaceField::touchesLiquid(int i, int j,
    std::span<const std::uint8_t> liquid, int nx) const
{
    return horizontal ? liquid[j * nx + i - 1] || liquid[j * nx + i]
                      : liquid[(j - 1) * nx + i] || liquid[j * nx + i];
}

void FlipSolver::FaceField::transfer(std::span<const FlipParticle> particles,
    std::span<const std::uint8_t> liquid, int nx)
{
    auto& momentum = delta.values_;
    std::ranges::fill(momentum, 0.0);
    std::ranges::fill(weight, 0.0);
    for (const auto& particle : particles) {
        const double velocity = horizontal ? particle.velocity.x : particle.velocity.y;
        // Equal particle masses cancel in the momentum/weight ratio.
        stencil(value, particle.position, [&](int face, double w) {
            momentum[face] += w * velocity;
            weight[face] += w;
        });
    }
    const int width = value.width();
    const int height = value.height();
    for (int j = 0; j < height; ++j) {
        for (int i = 0; i < width; ++i) {
            const int face = j * width + i;
            double velocity = 0.0;
            if (!wall(i, j)) {
                if (weight[face] > 0) {
                    velocity = momentum[face] / weight[face];
                } else if (touchesLiquid(i, j, liquid, nx)) {
                    // A particle exactly on a grid plane can leave a face of
                    // its own cell unsampled. Extend from deposited neighbors
                    // before projection so this face has a valid old velocity.
                    int count = 0;
                    neighbors(i, j, width, height, [&](int next) {
                        if (weight[next] <= 0 || wall(next % width, next / width)) return;
                        velocity += momentum[next] / weight[next];
                        ++count;
                    });
                    if (count > 0) velocity /= count;
                }
            }
            value.values_[face] = velocity;
        }
    }
    delta.values_ = value.values_;
}

void FlipSolver::FaceField::extrapolate(std::span<const std::uint8_t> liquid, int nx, int ny)
{
    const int width = value.width();
    const int height = value.height();
    for (int j = 0; j < height; ++j) {
        for (int i = 0; i < width; ++i) {
            const int face = j * width + i;
            const bool boundary = wall(i, j);
            const bool adjacent = !boundary && touchesLiquid(i, j, liquid, nx);
            layer[face] = adjacent ? 0 : -1;
            if (boundary) layer[face] = -2;
            delta.values_[face] = value.values_[face] - delta.values_[face];
            if (!adjacent) {
                value.values_[face] = 0.0;
                delta.values_[face] = 0.0;
            }
        }
    }
    // The projected field and its change use the same valid faces and weights.
    // Three layers cover the bilinear stencils and the bounded midpoint trace.
    for (int distance = 1; distance <= 3; ++distance) {
        for (int j = 0; j < height; ++j) {
            for (int i = 0; i < width; ++i) {
                const int face = j * width + i;
                if (layer[face] != -1) continue;
                double sum = 0.0;
                double change = 0.0;
                int count = 0;
                neighbors(i, j, width, height, [&](int next) {
                    if (layer[next] != distance - 1) return;
                    sum += value.values_[next];
                    change += delta.values_[next];
                    ++count;
                });
                if (count == 0) continue;
                layer[face] = distance;
                value.values_[face] = sum / count;
                delta.values_[face] = change / count;
            }
        }
    }
}

bool FlipSolver::initialize(const FlipSettings& settings, FlipScene scene)
{
    const auto positive = [](double v) { return std::isfinite(v) && v > 0; };
    if (settings.nx < 1 || settings.nx > 1024 || settings.ny < 1 || settings.ny > 1024 ||
        !positive(settings.cellSize) || !positive(settings.cellSize * 1024) ||
        !positive(settings.timeStep) || !positive(settings.density) ||
        !positive(settings.density * settings.cellSize * settings.cellSize / 4) ||
        !std::isfinite(settings.gravity) || settings.gravity < 0 ||
        !(settings.flipRatio >= 0 && settings.flipRatio <= 1) ||
        settings.maxSubsteps < 1 || settings.maxPressureIterations < 1) return false;

    settings_ = settings;
    const int nx = settings.nx;
    const int ny = settings.ny;
    const double h = settings.cellSize;
    u_.initialize(nx, ny, h, true);
    v_.initialize(nx, ny, h, false);
    pressure_ = StableFluidsGrid2d(nx, ny, h, {0.5, 0.5});
    const auto count = pressure_.values_.size();
    liquid_.resize(count);
    diagonal_.resize(count);
    rhs_.resize(count);
    residual_.resize(count);
    direction_.resize(count);
    product_.resize(count);
    active_.reserve(count);
    initialized_ = true;
    reset(scene);
    return true;
}

void FlipSolver::reset(FlipScene scene)
{
    if (!initialized_) return;
    particles_.clear();
    int columns = 0;
    int rows = 0;
    if (scene == FlipScene::StillWater) {
        columns = settings_.nx;
        rows = settings_.ny / 2;
    } else if (scene == FlipScene::DamBreak) {
        columns = std::max(1, settings_.nx / 4);
        rows = std::max(1, settings_.ny * 3 / 4);
    }
    for (int j = 0; j < rows * 2; ++j) {
        for (int i = 0; i < columns * 2; ++i) {
            const Vector2dd p{(i * 0.5 + 0.25) * settings_.cellSize, (j * 0.5 + 0.25) * settings_.cellSize};
            particles_.push_back({particles_.size(), p, {0, 0}});
        }
    }
    clearFields();
}

bool FlipSolver::setFlipRatio(double ratio)
{
    if (!(ratio >= 0 && ratio <= 1)) return false;
    settings_.flipRatio = ratio;
    return true;
}

bool FlipSolver::setParticles(std::span<const FlipParticle> particles)
{
    if (!initialized_) return false;
    const Vector2dd size = Vector2dd(settings_.nx, settings_.ny) * settings_.cellSize;
    for (const auto& p : particles) {
        if (!finite(p.position) || !std::isfinite(speed(p.velocity)) ||
            p.position.x < 0 || p.position.x >= size.x || p.position.y < 0 || p.position.y >= size.y) return false;
    }
    auto copy = std::vector<FlipParticle>(particles.begin(), particles.end());
    particles_.swap(copy);
    clearFields();
    return true;
}

void FlipSolver::clearFields()
{
    std::ranges::fill(u_.value.values_, 0.0);
    std::ranges::fill(v_.value.values_, 0.0);
    std::ranges::fill(pressure_.values_, 0.0);
    stats_ = {};
    measure();
}

double FlipSolver::particleMass() const
{
    return settings_.density * settings_.cellSize * settings_.cellSize / 4;
}

void FlipSolver::classify()
{
    const double h = settings_.cellSize;
    std::ranges::fill(liquid_, 0);
    for (const auto& p : particles_) {
        const int i = std::min(static_cast<int>(p.position.x / h), settings_.nx - 1);
        const int j = std::min(static_cast<int>(p.position.y / h), settings_.ny - 1);
        liquid_[j * settings_.nx + i] = 1;
    }
}

void FlipSolver::measure()
{
    classify();
    stats_.occupiedCells = std::accumulate(liquid_.begin(), liquid_.end(), 0);
    stats_.center = Vector2dd{0, 0};
    stats_.maxSpeed = stats_.frontX = stats_.kineticEnergy = stats_.potentialEnergy = 0;
    const double mass = particleMass();
    for (const auto& p : particles_) {
        const double s = speed(p.velocity);
        stats_.maxSpeed = std::max(stats_.maxSpeed, s);
        stats_.frontX = std::max(stats_.frontX, p.position.x);
        stats_.center += p.position;
        stats_.kineticEnergy += 0.5 * mass * s * s;
        stats_.potentialEnergy += mass * settings_.gravity * p.position.y;
    }
    if (!particles_.empty()) stats_.center = stats_.center / double(particles_.size());
}

bool FlipSolver::project(double dt)
{
    const int nx = settings_.nx;
    const int ny = settings_.ny;
    const double h = settings_.cellSize;
    auto& u = u_.value.values_;
    auto& v = v_.value.values_;
    auto& q = pressure_.values_;
    std::ranges::fill(q, 0.0);
    active_.clear();
    const auto divergence = [&](int cell) {
        const int face = cell + cell / nx;
        return (u[face + 1] - u[face] + v[cell + nx] - v[cell]) / h;
    };
    double sum = 0.0;
    double squared = 0.0;
    for (int j = 0; j < ny; ++j) {
        for (int i = 0; i < nx; ++i) {
            const int cell = j * nx + i;
            if (j > 0 && (liquid_[cell] || liquid_[cell - nx])) v[cell] -= dt * settings_.gravity;
            if (!liquid_[cell]) continue;
            active_.push_back(cell);
            diagonal_[cell] = (i > 0) + (i + 1 < nx) + (j > 0) + (j + 1 < ny);
        }
    }
    if (active_.empty()) return true;
    for (const int cell : active_) {
        rhs_[cell] = -divergence(cell);
        sum += rhs_[cell];
        squared += rhs_[cell] * rhs_[cell];
    }
    const double count = static_cast<double>(active_.size());
    const double before = std::sqrt(squared / count);
    if (!std::isfinite(before)) return false;
    // In a rectangular box with no internal solids only full occupancy can
    // disconnect a liquid component from air. Remove its constant null mode.
    const bool closed = active_.size() == liquid_.size();
    const double mean = closed ? sum / count : 0.0;
    const auto forNeighbors = [&](int cell, auto visit) {
        neighbors(cell % nx, cell / nx, nx, ny, [&](int next) {
            if (liquid_[next]) visit(next);
        });
    };
    const auto apply = [&](const std::vector<double>& x, int cell) {
        double result = diagonal_[cell] * x[cell];
        forNeighbors(cell, [&](int next) { result -= x[next]; });
        return result;
    };

    constexpr double absoluteTolerance = 1e-9;
    const double tolerance = std::max(absoluteTolerance, before * 1e-5);
    double error = before;
    for (const int cell : active_) {
        rhs_[cell] -= mean;
        residual_[cell] = rhs_[cell];
    }
    const auto trueResidual = [&] {
        double norm = 0.0;
        for (const int cell : active_) {
            residual_[cell] = rhs_[cell] - apply(q, cell);
            norm += residual_[cell] * residual_[cell];
        }
        return std::sqrt(norm / count);
    };
    int iterations = 0;
    if (closed) error = trueResidual();
    const auto precondition = [&](const auto& input, auto& work) {
        // Symmetric Gauss-Seidel preconditioning of the masked Laplacian.
        for (const int cell : active_) {
            double r = input[cell];
            forNeighbors(cell, [&](int next) { if (next < cell) r += work[next]; });
            work[cell] = r / diagonal_[cell];
        }
        double preconditionedSum = 0.0;
        for (auto it = active_.rbegin(); it != active_.rend(); ++it) {
            const int cell = *it;
            double upper = 0.0;
            forNeighbors(cell, [&](int next) { if (next > cell) upper += work[next]; });
            work[cell] += upper / diagonal_[cell];
            preconditionedSum += work[cell];
        }
        const double shift = closed ? preconditionedSum / count : 0.0;
        for (const int cell : active_) work[cell] -= shift;
    };
    const auto multiply = [&](const auto& input, auto& output) {
        for (const int cell : active_) output[cell] = apply(input, cell);
    };
    const bool solved = Detail::solveMacPressurePcg(active_, q, residual_, direction_, product_,
        error, iterations, settings_.maxPressureIterations, multiply, precondition,
        [&](double norm) { return std::sqrt(norm / count); },
        [&](double value) { return value <= tolerance; }, trueResidual);
    stats_.divergenceBefore = std::max(stats_.divergenceBefore, before);
    stats_.pressureResidual = std::max(stats_.pressureResidual, error);
    stats_.pressureIterations += iterations;
    if (!solved || !(error <= tolerance)) return false;

    // A uses unit-spacing differences on q/h^2. Subtract the physical gradient.
    const double gauge = closed ? std::accumulate(q.begin(), q.end(), 0.0) / count : 0.0;
    for (const int cell : active_) q[cell] = (q[cell] - gauge) * h * h;
    for (int j = 0; j < ny; ++j) {
        for (int i = 0; i < nx; ++i) {
            const int cell = j * nx + i;
            if (i > 0) u[cell + j] -= (q[cell] - q[cell - 1]) / h;
            if (j > 0) v[cell] -= (q[cell] - q[cell - nx]) / h;
        }
    }
    squared = 0.0;
    for (const int cell : active_) {
        const double d = divergence(cell);
        squared += d * d;
    }
    const double after = std::sqrt(squared / count);
    stats_.divergenceAfter = std::max(stats_.divergenceAfter, after);
    return std::isfinite(after) && after <= (before > 1e-5 ? before * 0.01 : 1e-7);
}

Math::Vector2dd FlipSolver::sampleVelocity(const Math::Vector2dd& p) const
{
    return {u_.value.sample(p), v_.value.sample(p)};
}

void FlipSolver::moveParticles(double dt)
{
    const Vector2dd upper = Vector2dd(settings_.nx, settings_.ny) * settings_.cellSize;
    const double blend = settings_.flipRatio;
    for (auto& particle : particles_) {
        const auto p = particle.position;
        const auto pic = sampleVelocity(p);
        const Vector2dd flip = particle.velocity + Vector2dd(u_.delta.sample(p), v_.delta.sample(p));
        particle.velocity = {std::lerp(pic.x, flip.x, blend), std::lerp(pic.y, flip.y, blend)};
        particle.position += sampleVelocity(p + pic * (0.5 * dt)) * dt;
        for (int axis = 0; axis < 2; ++axis) {
            if (particle.position[axis] < 0.0) {
                particle.position[axis] = 0.0;
                particle.velocity[axis] = std::max(0.0, particle.velocity[axis]);
                ++stats_.wallCorrections;
            } else if (particle.position[axis] >= upper[axis]) {
                particle.position[axis] = std::nextafter(upper[axis], 0.0);
                particle.velocity[axis] = std::min(0.0, particle.velocity[axis]);
                ++stats_.wallCorrections;
            }
        }
    }
}

bool FlipSolver::step(FlipTiming* timing)
{
    if (!initialized_) return false;
    using Clock = std::chrono::steady_clock;
    const auto measurePhase = [&](double FlipTiming::*field, auto operation) {
        const auto start = timing ? Clock::now() : Clock::time_point{};
        operation();
        if (timing) timing->*field += std::chrono::duration<double, std::milli>(Clock::now() - start).count();
    };
    if (timing) *timing = {};
    double remaining = stats_.unprocessedTime > 0 ? stats_.unprocessedTime : settings_.timeStep;
    stats_.substeps = stats_.pressureIterations = stats_.wallCorrections = 0;
    stats_.divergenceBefore = stats_.divergenceAfter = stats_.pressureResidual = 0.0;
    stats_.projectionConverged = true;
    const double maxTravel = settings_.cellSize * 0.5;
    while (remaining > 0 && stats_.substeps < settings_.maxSubsteps) {
        if (particles_.empty()) {
            stats_.time += remaining;
            remaining = 0;
            break;
        }
        measurePhase(&FlipTiming::transferMs, [&] {
            classify();
            u_.transfer(particles_, liquid_, settings_.nx);
            v_.transfer(particles_, liquid_, settings_.nx);
        });
        const double gravity = settings_.gravity;
        const double speedBound = stats_.maxSpeed;
        const double estimate = 0.5 * speedBound + std::hypot(0.5 * speedBound, std::sqrt(gravity) * std::sqrt(maxTravel));
        double dt = estimate > 0 ? std::min(remaining, maxTravel / estimate) : remaining;
        bool advanced = false;
        for (;;) {
            if (!(dt > 0 && (dt == remaining || remaining - dt < remaining))) break;
            measurePhase(&FlipTiming::projectionMs, [&] { stats_.projectionConverged = project(dt); });
            if (!stats_.projectionConverged) {
                // Restore the unprojected diagnostic fields. The particles and
                // time still represent the start of the failed substep.
                u_.transfer(particles_, liquid_, settings_.nx);
                v_.transfer(particles_, liquid_, settings_.nx);
                std::ranges::fill(pressure_.values_, 0.0);
                break;
            }
            measurePhase(&FlipTiming::extrapolationMs, [&] {
                u_.extrapolate(liquid_, settings_.nx, settings_.ny);
                v_.extrapolate(liquid_, settings_.nx, settings_.ny);
            });
            const auto maximum = [](const auto& values) {
                double max = 0;
                for (const double value : values) max = std::max(max, std::abs(value));
                return max;
            };
            const double gridSpeed = std::hypot(maximum(u_.value.values_), maximum(v_.value.values_));
            if (gridSpeed * dt <= maxTravel) {
                measurePhase(&FlipTiming::movementMs, [&] {
                    moveParticles(dt);
                    measure();
                });
                remaining -= dt;
                stats_.time += dt;
                ++stats_.substeps;
                advanced = true;
                break;
            }
            dt *= 0.5;
            measurePhase(&FlipTiming::transferMs, [&] {
                u_.transfer(particles_, liquid_, settings_.nx);
                v_.transfer(particles_, liquid_, settings_.nx);
            });
        }
        if (!advanced) break;
    }
    stats_.unprocessedTime = remaining;
    if (remaining != 0) return false;
    ++stats_.completedSteps;
    return true;
}

}
