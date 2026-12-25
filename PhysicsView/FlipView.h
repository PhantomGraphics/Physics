#pragma once

#include "../Core/Fluid/FlipSolver.h"

#include <chrono>
#include <optional>
#include <string>
#include <string_view>

namespace Phantom {

class FlipView {
public:
    void open();
    void close();
    void reset();
    void update();
    void draw(bool controls);
    std::optional<std::string> route(std::string_view command);

private:
    using Clock = std::chrono::steady_clock;
    bool advance();
    std::string stat(std::string_view name) const;

    Physics::FlipSolver solver_;
    Physics::FlipScene scene_ = Physics::FlipScene::DamBreak;
    Clock::time_point nextFrame_{};
    bool running_ = false;
    bool failed_ = false;
    int field_ = 0;
};

}
