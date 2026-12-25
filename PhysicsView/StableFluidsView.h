#pragma once

#include "../Core/Fluid/StableFluidsSolver.h"

#include <array>
#include <chrono>
#include <optional>
#include <string>
#include <string_view>

namespace Phantom {

class StableFluidsView {
public:
    void open();
    void close();
    void reset();
    void update();
    void draw(bool controls);
    std::optional<std::string> route(std::string_view command);

private:
    using Clock = std::chrono::steady_clock;
    bool configure(int resolution);
    bool step(bool measure = false);
    std::string stat(std::string_view name) const;

    Physics::StableFluidsSolver solver_;
    Physics::StableFluidsInput source_;
    std::optional<Physics::StableFluidsInput> brush_;
    int sourceUntil_ = 0;
    int view_ = 0;
    bool arrows_ = false;
    bool running_ = false;
    bool failed_ = false;
    double accumulator_ = 0.0;
    Clock::time_point previousFrame_{};
    std::uint64_t unconverged_ = 0;
    double maxWallSpeed_ = 0.0;

    static constexpr int warmupSteps_ = 30;
    static constexpr int measurementSteps_ = 300;
    int benchmarkSteps_ = 0;
    std::array<double, measurementSteps_> computeMs_{};
    std::array<double, measurementSteps_> frameMs_{};
    std::uint64_t benchmarkIterations_ = 0;
    std::uint64_t benchmarkUnconverged_ = 0;
    double lastComputeMs_ = 0.0;
    Physics::StableFluidsStepTiming phaseTime_;
    std::string benchmarkResult_;
};

}
