#pragma once

#include "CGLib/VkAppBase/ScenarioRunner/IScenarioDispatcher.h"
#include "CGLib/VkAppBase/ScenarioRunner/CommandQueue.h"

#include <filesystem>
#include <functional>
#include <mutex>
#include <optional>
#include <queue>
#include <string>
#include <vector>

namespace Phantom {

class RigidBodyWorld;

class RigidBodyCommandDispatcher : public IScenarioDispatcher {
public:
    void setWorld(RigidBodyWorld* w)         { world_ = w; }
    void setOnWorldChanged(std::function<void()> fn) { onWorldChanged_ = std::move(fn); }

    void processQueue();

    void dispatch(const std::string& command) override;
    std::vector<std::string> collectResponses() override;

    std::optional<std::filesystem::path> takePendingScreenshot();
    void signalScreenshotDone(bool ok, const std::string& path);

private:
    std::string route(const std::string& cmd);
    std::optional<std::string> routeJoint(const std::string& cmd);

    RigidBodyWorld*  world_          = nullptr;
    std::function<void()> onWorldChanged_;

    std::optional<std::filesystem::path> pendingScreenshot_;

    CommandQueue queue_;
};

} // namespace Phantom
