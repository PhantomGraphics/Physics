#include "Physics/World/Commands/RigidBodyCommandDispatcher.h"
#include "Physics/World/RigidBodyWorld.h"

#include "Physics/World/Commands/CommandParse.h"
#include <sstream>
#include <iomanip>

namespace Phantom {

namespace {

using CommandParse::parseFloat;
using CommandParse::parseFloats;
using CommandParse::parseInt;
using CommandParse::parseIntIn;
using CommandParse::split;

// Upper bound for a single "Step:N" so a typo cannot hang the viewer.
constexpr int kMaxStepCount = 1000000;

} // namespace

void RigidBodyCommandDispatcher::dispatch(const std::string& command) {
    queue_.submit(command);
}

std::vector<std::string> RigidBodyCommandDispatcher::collectResponses() {
    return queue_.collectResponses();
}

void RigidBodyCommandDispatcher::processQueue() {
    std::queue<std::string> local = queue_.takeAll();
    while (!local.empty()) {
        std::string resp = route(local.front());
        local.pop();
        if (!resp.empty()) queue_.respond(std::move(resp));
    }
}

std::optional<std::filesystem::path> RigidBodyCommandDispatcher::takePendingScreenshot() {
    std::optional<std::filesystem::path> p;
    p.swap(pendingScreenshot_);
    return p;
}

void RigidBodyCommandDispatcher::signalScreenshotDone(bool ok, const std::string& path) {
    queue_.respond(ok ? "OK" : "FAIL:" + path);
}

std::string RigidBodyCommandDispatcher::route(const std::string& cmd) {
    if (!world_) return "Error:world not set";
    if (auto result = routeJoint(cmd)) return *result;

    const std::string_view sv(cmd);

    if (cmd == "GetStatus")      return "OK";
    if (cmd == "GetBodyCount")   return "Count:" + std::to_string(world_->getWorld().getBodies().size());
    if (cmd == "GetContactCount") return "Contacts:" + std::to_string(world_->getWorld().getContacts().size());

    if (sv.rfind("GetBodyPositionY:", 0) == 0) {
        int index = -1;
        if (!parseInt(sv.substr(17), index)) return "Error:bad body index";
        const auto& bodies = world_->getWorld().getBodies();
        if (index < 0 || static_cast<size_t>(index) >= bodies.size())
            return "Error:BodyIndexOutOfRange:" + std::to_string(index);
        return std::to_string(bodies[index]->position.y);
    }

    if (sv.rfind("GetBodyVelocityY:", 0) == 0) {
        int index = -1;
        if (!parseInt(sv.substr(17), index)) return "Error:bad body index";
        const auto& bodies = world_->getWorld().getBodies();
        if (index < 0 || static_cast<size_t>(index) >= bodies.size())
            return "Error:BodyIndexOutOfRange:" + std::to_string(index);
        return std::to_string(bodies[index]->linearVelocity.y);
    }

    if (cmd == "Reset") {
        world_->reset();
        if (onWorldChanged_) onWorldChanged_();
        return "OK";
    }

    if (cmd == "Step") {
        world_->stepForced();
        if (onWorldChanged_) onWorldChanged_();
        return "OK";
    }

    if (sv.rfind("Step:", 0) == 0) {
        int n = 1;
        if (!parseIntIn(sv.substr(5), 0, kMaxStepCount, n)) return "Error:bad step count";
        for (int i = 0; i < n; ++i) world_->stepForced();
        if (onWorldChanged_) onWorldChanged_();
        return "OK";
    }

    if (sv.rfind("SetRunning:", 0) == 0) {
        bool on = false;
        if (!CommandParse::parseBool(sv.substr(11), on)) return "Error:expected true|false|1|0";
        world_->setRunning(on);
        return "OK";
    }

    if (sv.rfind("SetPreset:", 0) == 0) {
        std::string_view name = sv.substr(10);
        ScenePreset p;
        if      (name == "SphereDrop")        p = ScenePreset::SphereDrop;
        else if (name == "BoxDrop")            p = ScenePreset::BoxDrop;
        else if (name == "Stacking")           p = ScenePreset::Stacking;
        else if (name == "NewtonsCradle")      p = ScenePreset::NewtonsCradle;
        else if (name == "Billiards")          p = ScenePreset::Billiards;
        else if (name == "SphereBoxCollision") p = ScenePreset::SphereBoxCollision;
        // "Custom" is a real, explicit preset (an empty scene the caller then
        // populates via AddSphere/AddBox/AddFloor -- see scenarios/26_rigid_add_bodies.json),
        // accepted here same as any other named preset. Anything else is a typo,
        // not a scene: silently falling back to Custom would make a mistyped
        // preset name pass forever (see internal design notes 1.4).
        else if (name == "Custom")             p = ScenePreset::Custom;
        else return "Error:unknown preset '" + std::string(name) + "'";
        world_->setPreset(p);
        if (onWorldChanged_) onWorldChanged_();
        return "OK";
    }

    if (sv.rfind("SetGravity:", 0) == 0) {
        float g[3];
        if (!parseFloats(split(sv.substr(11), ':'), 3, g)) return "Error:expected x:y:z";
        world_->getWorld().params().gravity = {g[0], g[1], g[2]};
        return "OK";
    }

    if (sv.rfind("SetTimeStep:", 0) == 0) {
        float dt = 0.0f;
        if (!parseFloat(sv.substr(12), dt) || dt <= 0.0f) return "Error:timeStep must be positive";
        world_->getWorld().timeStep = dt;
        return "OK";
    }

    if (sv.rfind("SetSolverIter:", 0) == 0) {
        int n = 0;
        if (!parseIntIn(sv.substr(14), 1, 1000, n)) return "Error:expected an integer in [1, 1000]";
        world_->getWorld().params().solverIterations = n;
        return "OK";
    }

    if (sv == "GetBaumgarteBeta") return std::to_string(world_->getWorld().params().baumgarteBeta);

    if (sv.rfind("SetBaumgarteBeta:", 0) == 0) {
        float v = 0.0f;
        if (!parseFloat(sv.substr(17), v)) return "Error:bad float";
        world_->getWorld().params().baumgarteBeta = v;
        return "OK";
    }

    if (sv.rfind("AddSphere:", 0) == 0) {
        float v[5];  // px, py, pz, radius, mass
        if (!parseFloats(split(sv.substr(10), ':'), 5, v)) return "Error:expected px:py:pz:radius:mass";
        if (v[3] <= 0.0f) return "Error:radius must be positive";
        if (v[4] < 0.0f) return "Error:mass must be non-negative (0 = static)";
        world_->addSphere({v[0], v[1], v[2]}, v[3], v[4]);
        if (onWorldChanged_) onWorldChanged_();
        return "OK";
    }

    if (sv.rfind("AddBox:", 0) == 0) {
        float v[7];  // px, py, pz, hx, hy, hz, mass
        if (!parseFloats(split(sv.substr(7), ':'), 7, v)) return "Error:expected px:py:pz:hx:hy:hz:mass";
        if (v[3] <= 0.0f || v[4] <= 0.0f || v[5] <= 0.0f) return "Error:half extents must be positive";
        if (v[6] < 0.0f) return "Error:mass must be non-negative (0 = static)";
        world_->addBox({v[0], v[1], v[2]}, {v[3], v[4], v[5]}, v[6]);
        if (onWorldChanged_) onWorldChanged_();
        return "OK";
    }

    if (sv.rfind("AddFloor:", 0) == 0) {
        float y = 0.f;
        if (!parseFloat(sv.substr(9), y)) return "Error:bad float";
        world_->addFloor(y);
        if (onWorldChanged_) onWorldChanged_();
        return "OK";
    }

    if (sv.rfind("SaveScreenshot:", 0) == 0) {
        pendingScreenshot_ = std::filesystem::path(cmd.substr(15));
        return {};
    }

    return "Error:Unknown:" + cmd;
}

std::optional<std::string> RigidBodyCommandDispatcher::routeJoint(const std::string& cmd) {
    using namespace Physics;
    auto& solver = world_->getWorld();
    const std::string_view sv(cmd);
    const auto changed = [&] { if (onWorldChanged_) onWorldChanged_(); };
    if (cmd == "GetJointCount") return "Count:" + std::to_string(solver.getJoints().size());
    if (cmd == "ClearJoints") { solver.clearJoints(); changed(); return "OK"; }
    if (sv.starts_with("SetJointVisible:")) {
        bool visible;
        if (!CommandParse::parseBool(sv.substr(16), visible)) return "Error:expected boolean";
        world_->setJointsVisible(visible); changed(); return "OK";
    }
    const auto colon = sv.find(':');
    const auto name = sv.substr(0, colon);
    if (name == "RemoveJoint" || name == "GetJointState") {
        if (colon == sv.npos) return "Error:expected joint id";
        const auto token = sv.substr(colon + 1);
        JointId id = 0;
        const auto [end, ec] = std::from_chars(token.data(), token.data() + token.size(), id);
        if (ec != std::errc{} || end != token.data() + token.size() || id == 0) return "Error:bad joint id";
        if (name == "RemoveJoint") {
            if (!solver.removeJoint(id)) return "Error:joint not found";
            changed(); return "OK";
        }
        const auto s = solver.getJointState(id);
        if (!s) return "Error:joint not found";
        const auto index = [&](const RigidBody* body) {
            const auto& bodies = solver.getBodies();
            for (size_t i = 0; i < bodies.size(); ++i) if (body == bodies[i]) return static_cast<int>(i);
            return -1;
        };
        std::ostringstream out;
        out << std::setprecision(9) << "{\"id\":" << s->id << ",\"type\":\"" << jointTypeName(s->type)
            << "\",\"bodyA\":" << index(s->bodyA) << ",\"bodyB\":" << index(s->bodyB)
            << ",\"positionError\":" << s->positionError << ",\"angularError\":" << s->angularError
            << ",\"collideConnected\":" << (s->collideConnected ? "true" : "false") << "}";
        return out.str();
    }
    const bool distance = name == "AddDistanceJoint", ball = name == "AddBallJoint";
    const bool hinge = name == "AddHingeJoint", fixed = name == "AddFixedJoint";
    if (!distance && !ball && !hinge && !fixed) return std::nullopt;
    if (colon == sv.npos) return "Error:missing joint arguments";
    const auto parts = split(sv.substr(colon + 1), ':');
    const size_t count = distance ? 9 : (hinge ? 8 : 5);
    if (parts.size() != count && parts.size() != count + 1) return "Error:bad joint argument count";
    int ia = -1, ib = -1;
    const auto& bodies = solver.getBodies();
    if (!parseInt(parts[0], ia) || !parseInt(parts[1], ib) || ia < 0 || ib < -1 ||
        static_cast<size_t>(ia) >= bodies.size() || (ib >= 0 && static_cast<size_t>(ib) >= bodies.size()))
        return "Error:bad body index";
    bool collide = false;
    if (parts.size() == count + 1 && !CommandParse::parseBool(parts[count], collide)) return "Error:expected boolean";
    float v[7]{};
    for (size_t i = 2; i < count; ++i) if (!parseFloat(parts[i], v[i - 2])) return "Error:bad joint value";
    const auto fill = [&](JointParams& p) {
        p.bodyA = bodies[ia]; p.bodyB = ib == -1 ? nullptr : bodies[ib]; p.collideConnected = collide;
    };
    std::optional<JointId> id;
    if (distance) {
        DistanceJointParams p; fill(p);
        p.anchorA = {v[0],v[1],v[2]}; p.anchorB = {v[3],v[4],v[5]}; p.distance = v[6];
        id = solver.addDistanceJoint(p);
    } else if (hinge) {
        HingeJointParams p; fill(p); p.anchor = {v[0],v[1],v[2]}; p.axis = {v[3],v[4],v[5]};
        id = solver.addHingeJoint(p);
    } else if (ball) {
        BallJointParams p; fill(p); p.anchor = {v[0],v[1],v[2]}; id = solver.addBallJoint(p);
    } else {
        FixedJointParams p; fill(p); p.anchor = {v[0],v[1],v[2]}; id = solver.addFixedJoint(p);
    }
    if (!id) return "Error:invalid joint";
    changed();
    return "Joint:" + std::to_string(*id);
}

} // namespace Phantom
