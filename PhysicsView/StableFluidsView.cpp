#include "StableFluidsView.h"

#include "Physics/World/Commands/CommandParse.h"
#include "imgui.h"

#include <algorithm>
#include <cmath>
#include <format>

namespace Phantom {

void StableFluidsView::open()
{
    if (solver_.density().width() == 0) configure(64);
}

void StableFluidsView::close()
{
    running_ = false;
    brush_.reset();
    accumulator_ = 0.0;
    previousFrame_ = {};
    benchmarkSteps_ = 0;
}

void StableFluidsView::reset()
{
    close();
    solver_.reset();
    unconverged_ = 0;
    maxWallSpeed_ = 0.0;
    failed_ = false;
    benchmarkResult_.clear();
}

bool StableFluidsView::configure(int resolution)
{
    Physics::StableFluidsSettings settings{resolution, resolution, 1.0 / resolution, 1.0 / 60.0};
    settings.viscosity = 1e-5;
    settings.densityDiffusivity = 2e-5;
    settings.buoyancy = 0.08;
    settings.diffusionIterations = 12;
    settings.projectionAbsoluteTolerance = 0.003;
    if (!solver_.initialize(settings)) return false;
    reset();
    sourceUntil_ = 0;
    return true;
}

bool StableFluidsView::step(bool measure)
{
    std::array<Physics::StableFluidsInput, 2> inputs;
    std::size_t count = 0;
    const auto stepIndex = solver_.stats().completedSteps;
    if (stepIndex < static_cast<std::uint64_t>(sourceUntil_)) inputs[count++] = source_;
    if (brush_) inputs[count++] = *brush_;
    for (std::size_t i = 0; i < count; ++i) inputs[i].step = stepIndex;
    Physics::StableFluidsStepTiming timing;
    const auto start = measure ? Clock::now() : Clock::time_point{};
    if (!solver_.step({inputs.data(), count}, measure ? &timing : nullptr)) {
        running_ = false;
        failed_ = true;
        return false;
    }
    if (measure) {
        lastComputeMs_ = std::chrono::duration<double, std::milli>(Clock::now() - start).count();
        phaseTime_.projectionMs += timing.projectionMs;
        phaseTime_.diffusionMs += timing.diffusionMs;
        phaseTime_.advectionMs += timing.advectionMs;
    }
    unconverged_ += !solver_.stats().projectionConverged;
    const auto& u = solver_.u();
    const auto& v = solver_.v();
    for (int j = 0; j < u.height(); ++j) {
        const auto row = static_cast<std::size_t>(j) * u.width();
        maxWallSpeed_ = std::max({maxWallSpeed_, std::abs(u.values()[row]),
            std::abs(u.values()[row + u.width() - 1])});
    }
    for (int i = 0; i < v.width(); ++i) {
        const auto top = static_cast<std::size_t>(v.height() - 1) * v.width() + i;
        maxWallSpeed_ = std::max({maxWallSpeed_, std::abs(v.values()[i]), std::abs(v.values()[top])});
    }
    return true;
}

void StableFluidsView::update()
{
    const auto now = Clock::now();
    const double elapsed = previousFrame_ == Clock::time_point{} ? 0.0 :
        std::chrono::duration<double>(now - previousFrame_).count();
    previousFrame_ = now;
    if (benchmarkSteps_ > 0) {
        const int index = benchmarkSteps_ - warmupSteps_ - 1;
        if (index > 0) frameMs_[index - 1] = elapsed * 1000.0;
        if (index == measurementSteps_) {
            std::ranges::sort(computeMs_);
            std::ranges::sort(frameMs_);
            constexpr auto lowMiddle = measurementSteps_ / 2 - 1;
            constexpr auto highMiddle = measurementSteps_ / 2;
            constexpr auto p95 = (measurementSteps_ * 95 + 99) / 100 - 1;
            benchmarkResult_ = std::format(
                "grid={} warmup={} samples={} iterations={} unconverged={} compute_p50_ms={:.3f} "
                "compute_p95_ms={:.3f} frame_p50_ms={:.3f} frame_p95_ms={:.3f} "
                "projection_mean_ms={:.3f} diffusion_mean_ms={:.3f} advection_mean_ms={:.3f}",
                solver_.settings().nx, warmupSteps_, measurementSteps_,
                benchmarkIterations_, benchmarkUnconverged_,
                (computeMs_[lowMiddle] + computeMs_[highMiddle]) * 0.5, computeMs_[p95],
                (frameMs_[lowMiddle] + frameMs_[highMiddle]) * 0.5, frameMs_[p95],
                phaseTime_.projectionMs / measurementSteps_, phaseTime_.diffusionMs / measurementSteps_,
                phaseTime_.advectionMs / measurementSteps_);
            benchmarkSteps_ = 0;
            return;
        }
        if (!step(index >= 0)) {
            benchmarkSteps_ = 0;
            benchmarkResult_ = "Error:Stable Fluids step failed";
            return;
        }
        if (index >= 0) {
            computeMs_[index] = lastComputeMs_;
            benchmarkIterations_ += solver_.stats().projectionIterations;
            benchmarkUnconverged_ += !solver_.stats().projectionConverged;
        }
        ++benchmarkSteps_;
        return;
    }
    if (!running_) return;

    const double dt = solver_.settings().timeStep;
    // Bound catch-up work after a slow frame or a suspended window.
    accumulator_ = std::min(accumulator_ + elapsed, 2.0 * dt);
    while (accumulator_ >= dt && step()) accumulator_ -= dt;
}

std::string StableFluidsView::stat(std::string_view name) const
{
    const auto& stats = solver_.stats();
    if (name == "steps") return std::to_string(stats.completedSteps);
    if (name == "unconverged") return std::to_string(unconverged_);
    if (name == "wallSpeed") return std::format("{:.17g}", maxWallSpeed_);
    if (name == "divergence") return std::format("{:.17g}", stats.divergenceRmsAfter);
    if (name == "totalDensity") return std::format("{:.17g}", stats.totalDensity);
    if (name == "peakDensity") return std::format("{:.17g}", stats.peakDensity);
    if (name == "minDensity") return std::format("{:.12f}", stats.minDensity);
    if (name == "centerX" || name == "centerY") {
        double moment = 0.0;
        const auto& density = solver_.density();
        const double h = solver_.settings().cellSize;
        for (int j = 0; j < density.height(); ++j) {
            for (int i = 0; i < density.width(); ++i) {
                const auto pos = density.samplePosition(i, j);
                moment += (name == "centerX" ? pos.x : pos.y) * density.values()[j * density.width() + i];
            }
        }
        return std::format("{:.17g}", stats.totalDensity > 0.0 ? moment * h * h / stats.totalDensity : 0.0);
    }
    return "Error:unknown Stable Fluids statistic";
}

std::optional<std::string> StableFluidsView::route(std::string_view command)
{
    const auto name = command.substr(0, command.find(':'));
    const auto arg = command.size() > name.size() ? command.substr(name.size() + 1) : std::string_view{};
    if (!name.starts_with("StableFluids") && name != "GetStableFluidsStat") return std::nullopt;
    if (name == "StableFluidsConfigure") {
        int resolution = 0;
        if (!CommandParse::parseIntIn(arg, 16, 256, resolution) || !configure(resolution))
            return "Error:expected a grid resolution from 16 to 256";
        return "OK";
    }
    open();
    if (name == "GetStableFluidsStat") return stat(arg);
    if (name == "StableFluidsBenchmarkResult") return benchmarkResult_.empty() ? "Pending" : benchmarkResult_;
    if (name == "StableFluidsReset") {
        reset();
        return "OK";
    }
    if (benchmarkSteps_ > 0) return "Error:benchmark in progress";
    if (name == "StableFluidsRunning") {
        if (!CommandParse::parseBool(arg, running_)) return "Error:expected true or false";
        accumulator_ = 0.0;
        previousFrame_ = {};
        return "OK";
    }
    if (name == "StableFluidsStep") {
        running_ = false;
        return step() ? "OK" : "Error:Stable Fluids step failed";
    }
    if (name == "StableFluidsDisplay") {
        if (arg == "density") view_ = 0;
        else if (arg == "divergence") view_ = 1;
        else return "Error:expected density or divergence";
        return "OK";
    }
    if (name == "StableFluidsArrows") {
        return CommandParse::parseBool(arg, arrows_) ? "OK" : "Error:expected true or false";
    }
    if (name == "StableFluidsSource") {
        const auto parts = CommandParse::split(arg, ',');
        Physics::StableFluidsInput input;
        int end = 0;
        if (parts.size() != 7 || !CommandParse::parseIntIn(parts[0], 0, 1000000, end) ||
            !CommandParse::parseDouble(parts[1], input.center.x) ||
            !CommandParse::parseDouble(parts[2], input.center.y) ||
            !CommandParse::parseDouble(parts[3], input.radius) || input.radius <= 0.0 ||
            !CommandParse::parseDouble(parts[4], input.densityRate) || input.densityRate < 0.0 ||
            !CommandParse::parseDouble(parts[5], input.acceleration.x) ||
            !CommandParse::parseDouble(parts[6], input.acceleration.y))
            return "Error:expected endStep,x,y,radius,densityRate,ax,ay";
        sourceUntil_ = end;
        source_ = input;
        return "OK";
    }
    if (name == "StableFluidsBenchmark") {
        reset();
        benchmarkIterations_ = 0;
        benchmarkUnconverged_ = 0;
        phaseTime_ = {};
        benchmarkSteps_ = 1;
        return "OK";
    }
    return "Error:unknown Stable Fluids command";
}

void StableFluidsView::draw(bool controls)
{
    const auto* viewport = ImGui::GetMainViewport();
    ImGui::SetNextWindowPos(viewport->WorkPos);
    ImGui::SetNextWindowSize(viewport->WorkSize);
    const auto flags = ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove |
        ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoBringToFrontOnFocus;
    brush_.reset();
    if (ImGui::Begin("Stable Fluids", nullptr, flags)) {
        if (controls) {
            ImGui::BeginDisabled(benchmarkSteps_ > 0);
            if (ImGui::Button(running_ ? "Pause" : "Play")) route(running_ ? "StableFluidsRunning:false" : "StableFluidsRunning:true");
            ImGui::SameLine();
            if (ImGui::Button("Step")) route("StableFluidsStep");
            ImGui::SameLine();
            if (ImGui::Button("Reset")) route("StableFluidsReset");
            ImGui::SameLine();
            ImGui::Checkbox("Velocity arrows", &arrows_);
            ImGui::SameLine();
            ImGui::SetNextItemWidth(130.0f);
            ImGui::Combo("Field", &view_, "Density\0Divergence\0");
            ImGui::EndDisabled();
            const auto& stats = solver_.stats();
            ImGui::Text("Step %llu   Smoke %.4g m^2   Divergence RMS %.3g /s   Unconverged %llu",
                static_cast<unsigned long long>(stats.completedSteps), stats.totalDensity, stats.divergenceRmsAfter,
                static_cast<unsigned long long>(unconverged_));
            ImGui::TextUnformatted(failed_ ? "Simulation step failed. Reset to continue." :
                "Drag on the grid to add smoke and push the flow. Divergence: blue negative, red positive.");
        }
        const ImVec2 available = ImGui::GetContentRegionAvail();
        const float side = std::min(available.x, available.y);
        if (side > 0.0f) {
            const ImVec2 cursor = ImGui::GetCursorScreenPos();
            const ImVec2 origin(cursor.x + (available.x - side) * 0.5f, cursor.y);
            ImGui::SetCursorScreenPos(origin);
            ImGui::InvisibleButton("Grid", {side, side});
            const auto& io = ImGui::GetIO();
            if (controls && benchmarkSteps_ == 0 && ImGui::IsItemActive() &&
                ImGui::IsMouseDown(ImGuiMouseButton_Left)) {
                const double x = (io.MousePos.x - origin.x) / side;
                const double y = 1.0 - (io.MousePos.y - origin.y) / side;
                if (x >= 0.0 && x <= 1.0 && y >= 0.0 && y <= 1.0) {
                    brush_ = Physics::StableFluidsInput{0, {x, y}, 0.065, 2.0,
                        {std::clamp(45.0 * io.MouseDelta.x / side, -3.0, 3.0),
                         std::clamp(-45.0 * io.MouseDelta.y / side, -3.0, 3.0)}};
                }
            }
            auto* draw = ImGui::GetWindowDrawList();
            const auto& density = solver_.density();
            const auto& u = solver_.u();
            const auto& v = solver_.v();
            const int n = density.width();
            const float pixelsPerCell = side / n;
            const int arrowStride = std::max(1, n / 16);
            for (int j = 0; j < n; ++j) {
                for (int i = 0; i < n; ++i) {
                    const auto cell = j * n + i;
                    const auto left = j * (n + 1) + i;
                    const double ux = u.values()[left];
                    const double uy = v.values()[cell];
                    ImU32 color;
                    if (view_ == 0) {
                        const auto t = static_cast<int>(200.0 * std::clamp(density.values()[cell], 0.0, 1.0));
                        color = IM_COL32(12 + t, 20 + t, 30 + t, 255);
                    } else {
                        const double div = (u.values()[left + 1] - ux + v.values()[cell + n] - uy) * n;
                        const int t = static_cast<int>(220.0 * std::clamp(std::abs(div) / 0.01, 0.0, 1.0));
                        color = div < 0.0 ? IM_COL32(16, 18, 24 + t, 255) : IM_COL32(16 + t, 18, 24, 255);
                    }
                    const ImVec2 lo(origin.x + i * pixelsPerCell, origin.y + (n - 1 - j) * pixelsPerCell);
                    const ImVec2 hi(origin.x + (i + 1) * pixelsPerCell, origin.y + (n - j) * pixelsPerCell);
                    draw->AddRectFilled(lo, hi, color);
                }
            }
            if (arrows_) {
                for (int j = arrowStride / 2; j < n; j += arrowStride) {
                    for (int i = arrowStride / 2; i < n; i += arrowStride) {
                        const int left = j * (n + 1) + i;
                        const int bottom = j * n + i;
                        const double x = 0.5 * (u.values()[left] + u.values()[left + 1]);
                        const double y = -0.5 * (v.values()[bottom] + v.values()[bottom + n]);
                        const double speed = std::hypot(x, y);
                        if (speed < 1e-5) continue;
                        const ImVec2 start(origin.x + (i + 0.5f) * pixelsPerCell,
                            origin.y + (n - j - 0.5f) * pixelsPerCell);
                        const double scale = side * std::min(0.15, 0.04 / speed);
                        const ImVec2 end(start.x + static_cast<float>(x * scale), start.y + static_cast<float>(y * scale));
                        const float dx = end.x - start.x;
                        const float dy = end.y - start.y;
                        const auto color = IM_COL32(240, 192, 90, 255);
                        draw->AddLine(start, end, color);
                        draw->AddTriangleFilled(end, {end.x - 0.28f * dx - 0.16f * dy, end.y - 0.28f * dy + 0.16f * dx},
                            {end.x - 0.28f * dx + 0.16f * dy, end.y - 0.28f * dy - 0.16f * dx}, color);
                    }
                }
            }
            draw->AddRect(origin, {origin.x + side, origin.y + side}, IM_COL32(125, 139, 155, 255));
        }
    }
    ImGui::End();
}

}
