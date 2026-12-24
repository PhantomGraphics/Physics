#include "FlipView.h"

#include "Physics/World/Commands/CommandParse.h"
#include "imgui.h"

#include <algorithm>
#include <cmath>
#include <format>

namespace Phantom {

void FlipView::open()
{
    if (solver_.u().width() == 0) solver_.initialize({}, scene_);
}

void FlipView::close()
{
    running_ = false;
    nextFrame_ = {};
}

void FlipView::reset()
{
    close();
    solver_.reset(scene_);
    failed_ = false;
}

bool FlipView::advance()
{
    failed_ = !solver_.step();
    if (failed_) close();
    return !failed_;
}

void FlipView::update()
{
    if (!running_) return;
    const auto now = Clock::now();
    if (now < nextFrame_) return;
    nextFrame_ = now + std::chrono::duration_cast<Clock::duration>(
        std::chrono::duration<double>(solver_.settings().timeStep));
    advance();
}

std::string FlipView::stat(std::string_view name) const
{
    const auto& s = solver_.stats();
    if (name == "steps") return std::to_string(s.completedSteps);
    if (name == "particles") return std::to_string(solver_.particles().size());
    if (name == "converged") return s.projectionConverged ? "true" : "false";
    if (name == "centerX") return std::format("{:.17g}", s.center.x);
    if (name == "centerY") return std::format("{:.17g}", s.center.y);
    if (name == "maxSpeed") return std::format("{:.17g}", s.maxSpeed);
    if (name == "frontX") return std::format("{:.17g}", s.frontX);
    if (name == "divergence") return std::format("{:.17g}", s.divergenceAfter);
    if (name == "unprocessedTime") return std::format("{:.17g}", s.unprocessedTime);
    return "Error:unknown FLIP statistic";
}

std::optional<std::string> FlipView::route(std::string_view command)
{
    const auto separator = command.find(':');
    const auto name = command.substr(0, separator);
    const auto arg = separator == std::string_view::npos ? std::string_view{} : command.substr(separator + 1);
    if (!name.starts_with("Flip") && name != "GetFlipStat") return std::nullopt;
    open();
    if (name == "GetFlipStat") return stat(arg);
    if (name == "FlipScene") {
        if (arg == "still-water") scene_ = Physics::FlipScene::StillWater;
        else if (arg == "dam-break") scene_ = Physics::FlipScene::DamBreak;
        else return "Error:expected still-water or dam-break";
        reset();
        return "OK";
    }
    if (name == "FlipResolution") {
        int ny = 0;
        if (!CommandParse::parseIntIn(arg, 32, 64, ny) || (ny != 32 && ny != 64))
            return "Error:expected 32 or 64 rows";
        auto settings = solver_.settings();
        settings.ny = ny;
        settings.nx = 2 * ny;
        settings.cellSize = 1.0 / ny;
        if (!solver_.initialize(settings, scene_)) return "Error:invalid FLIP configuration";
        close();
        failed_ = false;
        return "OK";
    }
    if (name == "FlipRatio") {
        double ratio = 0.0;
        return CommandParse::parseDouble(arg, ratio) && solver_.setFlipRatio(ratio)
            ? "OK" : "Error:expected a FLIP ratio in [0, 1]";
    }
    if (name == "FlipDisplay") {
        if (arg == "particles") field_ = 0;
        else if (arg == "cells") field_ = 1;
        else if (arg == "pressure") field_ = 2;
        else if (arg == "velocity") field_ = 3;
        else return "Error:expected particles, cells, pressure or velocity";
        return "OK";
    }
    if (name == "FlipRunning") {
        if (!CommandParse::parseBool(arg, running_)) return "Error:expected true or false";
        nextFrame_ = {};
        return "OK";
    }
    if (name == "FlipReset") {
        reset();
        return "OK";
    }
    if (name == "FlipStep") {
        close();
        return advance() ? "OK" : "Error:FLIP interval incomplete";
    }
    return "Error:unknown FLIP command";
}

void FlipView::draw(bool controls)
{
    const auto* viewport = ImGui::GetMainViewport();
    ImGui::SetNextWindowPos(viewport->WorkPos);
    ImGui::SetNextWindowSize(viewport->WorkSize);
    constexpr auto flags = ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove |
        ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoBringToFrontOnFocus;
    if (!ImGui::Begin("FLIP", nullptr, flags)) {
        ImGui::End();
        return;
    }

    const auto& settings = solver_.settings();
    if (controls) {
        int scene = scene_ == Physics::FlipScene::DamBreak ? 0 : 1;
        ImGui::SetNextItemWidth(140);
        if (ImGui::Combo("Scene", &scene, "Dam break\0Still water\0"))
            route(scene == 0 ? "FlipScene:dam-break" : "FlipScene:still-water");
        ImGui::SameLine();
        int resolution = settings.ny == 64 ? 1 : 0;
        ImGui::SetNextItemWidth(100);
        if (ImGui::Combo("Grid", &resolution, "64 x 32\0" "128 x 64\0"))
            route(resolution == 0 ? "FlipResolution:32" : "FlipResolution:64");
        ImGui::SameLine();
        ImGui::SetNextItemWidth(160);
        float ratio = static_cast<float>(settings.flipRatio);
        if (ImGui::SliderFloat("FLIP ratio", &ratio, 0, 1)) solver_.setFlipRatio(ratio);
        ImGui::SameLine();
        if (ImGui::Button(running_ ? "Pause" : "Play")) route(running_ ? "FlipRunning:false" : "FlipRunning:true");
        ImGui::SameLine();
        if (ImGui::Button("Step")) route("FlipStep");
        ImGui::SameLine();
        if (ImGui::Button("Reset")) route("FlipReset");
        ImGui::SetNextItemWidth(140);
        ImGui::Combo("Display", &field_, "Particles\0Liquid cells\0Pressure impulse\0Face velocity\0");
        ImGui::SameLine();
        ImGui::Text("%.2f s   %zu particles", solver_.stats().time, solver_.particles().size());
        if (failed_) ImGui::TextUnformatted("Step incomplete. See convergence and remaining time in the command panel.");
    }
    const ImVec2 available = ImGui::GetContentRegionAvail();
    const auto origin = ImGui::GetCursorScreenPos();
    const float pixel = std::min(available.x / settings.nx, available.y / settings.ny);
    if (pixel > 0) {
        const float width = pixel * settings.nx;
        const float height = pixel * settings.ny;
        const ImVec2 top{origin.x + (available.x - width) * 0.5f, origin.y + (available.y - height) * 0.5f};
        auto* draw = ImGui::GetWindowDrawList();
        const auto point = [&](double x, double y) {
            return ImVec2{top.x + float(x) * pixel, top.y + height - float(y) * pixel};
        };
        draw->AddRectFilled(top, {top.x + width, top.y + height}, IM_COL32(13, 23, 35, 255));
        if (field_ == 1 || field_ == 2) {
            const auto pressure = solver_.pressure().values();
            double scale = 0.0;
            for (const auto q : pressure) scale = std::max(scale, std::abs(q));
            for (int j = 0; j < settings.ny; ++j) {
                for (int i = 0; i < settings.nx; ++i) {
                    const int cell = j * settings.nx + i;
                    const double q = pressure[cell];
                    if (field_ == 1 && !solver_.liquid()[cell]) continue;
                    if (field_ == 2 && q == 0.0) continue;
                    const int amount = field_ == 2 ? static_cast<int>(150 * std::abs(q) / scale) : 72;
                    const auto color = q < 0 && field_ == 2 ? IM_COL32(65 + amount, 69, 100, 255)
                        : IM_COL32(28, 72 + amount, 104 + amount, 255);
                    draw->AddRectFilled(point(i, j + 1), point(i + 1, j), color);
                }
            }
        } else if (field_ == 3) {
            const auto drawFaces = [&](const auto& field, bool horizontal) {
                for (int j = 0; j < field.height(); j += 2) {
                    for (int i = 0; i < field.width(); i += 2) {
                        const double value = field.values()[j * field.width() + i];
                        if (std::abs(value) < 1e-5) continue;
                        const auto p = field.samplePosition(i, j) / settings.cellSize;
                        const double offset = std::clamp(value, -1.0, 1.0) * 0.9;
                        draw->AddLine(point(p.x, p.y),
                            point(p.x + (horizontal ? offset : 0), p.y + (horizontal ? 0 : offset)),
                            horizontal ? IM_COL32(82, 199, 251, 255) : IM_COL32(251, 183, 105, 255));
                    }
                }
            };
            drawFaces(solver_.u(), true);
            drawFaces(solver_.v(), false);
        } else {
            for (const auto& p : solver_.particles()) {
                draw->AddCircleFilled(point(p.position.x / settings.cellSize, p.position.y / settings.cellSize),
                    std::max(1.0f, pixel * 0.16f), IM_COL32(83, 201, 241, 255), 6);
            }
        }
        draw->AddRect(top, {top.x + width, top.y + height}, IM_COL32(108, 135, 151, 255));
    }
    ImGui::End();
}

}
