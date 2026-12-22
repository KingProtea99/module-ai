// A guard who patrols, sees, hears, remembers and chases, on the module's real functions with real walls.
#include "ai/sim/Patrol.h"
#include "ai/sim/Perception.h"
#include "ai/sim/Route.h"
#include "ai/sim/Utility.h"

#include "mealkit/core/DetMath.h"
#include "mealkit/editor/ModuleDemo.h"
#include "mealkit/scene/Scene.h"

#include <cmath>
#include <memory>

namespace {

using mealkit::f32;
using mealkit::i32;
using mealkit::u32;
using mealkit::Vec3;

constexpr f32 kPi = mealkit::kDetPi;

constexpr f32 kWide = 26.0f, kDeep = 15.0f;
struct Wall {
    Vec3 center, half;
};
constexpr Wall kWalls[] = {{{9, 1, 5}, {0.3f, 1, 3}}, {{14, 1, 10.5f}, {4, 1, 0.3f}}, {{19, 1, 4}, {0.3f, 1, 2.5f}}, {{5, 1, 11}, {2, 1, 0.3f}}};
constexpr u32 kGuardId = 1, kPlayerId = 2;
enum State : u32 { kPatrol, kSearch, kChase, kStates };
constexpr const char* kNames[kStates] = {"Patrol", "Search", "Chase"};

struct World {
    mealkit::physics::PhysicsWorld physics;
    mealkit::sim::NavGrid grid;
    mealkit::sim::NavSearch search;
    mealkit::scene::ScenePath path;

    World() {
        physics.init(64, 1);
        mealkit::physics::BodyDesc d;
        d.motion = mealkit::physics::Motion::Static;
        d.position = {kWide * 0.5f, -0.5f, kDeep * 0.5f};
        physics.createBox({kWide * 0.5f, 0.5f, kDeep * 0.5f}, d);
        for (const Wall& w : kWalls) {
            d.position = w.center;
            physics.createBox(w.half, d);
        }
        physics.optimize();
        grid = mealkit::sim::bakeNavGrid(physics, {0, -1, 0}, {kWide, 3, kDeep}, {});
        path.points = {{3, 0, 3}, {15, 0, 2.5f}, {23, 0, 8}, {15, 0, 13}, {4, 0, 8}};
        path.closed = true;
        f32 length = 0.0f;
        for (size_t i = 0; i <= path.points.size(); ++i) {
            path.distance.push_back(static_cast<u32>(length * 1000.0f));
            const Vec3 leg = path.points[(i + 1) % path.points.size()] - path.points[i % path.points.size()];
            length += std::sqrt(mealkit::lengthSq(leg));
        }
        path.length = path.distance.back();
    }
};
struct Guard {
    Vec3 feet{3, 0, 3}, forward{1, 0, 0};
    ai::Brain brain;
    ai::Awareness knows;
    ai::Patrol patrol;
    ai::Route route;
    i32 scores[kStates] = {};
};

bool inWall(Vec3 p, f32 radius) {
    for (const Wall& w : kWalls)
        if (std::fabs(p.x - w.center.x) < w.half.x + radius && std::fabs(p.z - w.center.z) < w.half.z + radius) return true;
    return p.x < radius || p.z < radius || p.x > kWide - radius || p.z > kDeep - radius;
}
Vec3 eyeHeight(Vec3 feet) { return {feet.x, 1.0f, feet.z}; }

} // namespace

MEALKIT_MODULE_DEMO(ai_demo, "ai", "Sneak past a guard who sees, hears and remembers") {
    static mealkit::editor::ModuleDemo demo = mealkit::editor::ModuleDemo::atGameRate();
    static std::unique_ptr<World> world;
    static Guard guard;
    static ai::NoiseList noises;
    static ai::Tuning tuning;
    static Vec3 player, aim;
    static f32 range = 9.0f, halfAngle = 40.0f;

    const u32 steps = demo.begin(window, "Sight with walls in the way, noises, a memory of where the target was, paths around walls, and a choice between states by score. Whole-number "
                                         "scores and a fixed order: every machine's guard decides the same.");
    if (!world) world = std::make_unique<World>();
    if (demo.restarted()) guard = {}, noises = {}, tuning = {}, range = 9.0f, halfAngle = 40.0f, player = {23, 0, 13}, aim = player;

    ai::Eye eye;
    const auto look = [&] {
        eye.position = eyeHeight(guard.feet), eye.forward = guard.forward, eye.range = range;
        eye.cosHalfFov = mealkit::detCos(halfAngle * kPi / 180.0f);
    };
    for (u32 i = 0; i < steps; ++i) {
        const u32 tick = demo.nextTick();
        const f32 dt = mealkit::Ticks{1}.toSeconds();
        const Vec3 to = aim - player;
        const f32 far = std::sqrt(to.x * to.x + to.z * to.z);
        if (far > 0.1f) { // slides along walls
            const f32 walk = std::min(4.0f * dt, far) / far;
            const Vec3 alongX{player.x + to.x * walk, 0, player.z}, alongZ{player.x, 0, player.z + to.z * walk};
            if (!inWall(alongX, 0.4f)) player.x = alongX.x;
            if (!inWall({player.x, 0, alongZ.z}, 0.4f)) player.z = alongZ.z;
        }

        // ---- What the guard notices
        look();
        const ai::Candidate candidate{kPlayerId, eyeHeight(player), mealkit::physics::kInvalidBody};
        const bool sawBefore = guard.knows.visible, knewBefore = ai::hasTarget(guard.knows);
        ai::see(guard.knows, eye, world->physics, kGuardId, mealkit::physics::kInvalidBody, &candidate, 1, tick, tuning, 0.3f);
        ai::Noise noise;
        if (ai::hear(noises, guard.feet, 1.0f, kGuardId, tick, tuning, noise)) ai::notice(guard.knows, noise, tick);
        if (guard.knows.visible && !sawBefore) demo.event("sees you");
        if (!guard.knows.visible && sawBefore) demo.event("lost sight of you");
        if (knewBefore && !ai::hasTarget(guard.knows)) demo.event("forgot about you");

        // ---- What it decides: scores from 0 to 1000
        const Vec3 gap = guard.knows.lastKnown - eye.position;
        const i32 distance = static_cast<i32>(std::sqrt(mealkit::lengthSq(gap)) * 1000.0f);
        const i32 near = ai::response(ai::Curve::Inverse, ai::normalize(distance, 0, static_cast<i32>(range * 2000.0f)));
        guard.scores[kPatrol] = 300;
        guard.scores[kSearch] = ai::hasTarget(guard.knows) && !guard.knows.visible ? 600 : 0;
        guard.scores[kChase] = ai::Score().mul(guard.knows.visible ? ai::kOne : 0).mul(near).done(2);
        ai::Chooser pick(guard.brain.state);
        for (u32 s = 0; s < kStates; ++s) pick.offer(s, guard.scores[s]);
        if (ai::think(guard.brain, pick, tick, tuning)) demo.event("%s -> %s", kNames[guard.brain.previous], kNames[guard.brain.state]);

        // ---- Where it walks
        const Vec3 goal = guard.brain.state == kPatrol ? ai::patrolTarget(guard.patrol, world->path, guard.feet, {}) : Vec3{guard.knows.lastKnown.x, 0, guard.knows.lastKnown.z};
        const bool somewhere = guard.brain.state == kPatrol || ai::hasTarget(guard.knows);
        if (somewhere && mealkit::lengthSq(goal - guard.route.target) > 0.25f) ai::setTarget(guard.route, goal);
        u32 budget = 1;
        ai::FollowParams follow;
        follow.speed = guard.brain.state == kChase ? 3.4f : 2.0f;
        follow.stopDistance = 0.6f;
        const Vec3 velocity = somewhere ? ai::follow(guard.route, world->grid, world->search, guard.feet, budget, follow) : Vec3{};
        guard.feet = guard.feet + velocity * dt;
        const Vec3 facing = guard.knows.visible ? Vec3{gap.x, 0, gap.z} : velocity;
        if (mealkit::lengthSq(facing) > 0.01f) {
            const Vec3 turned = guard.forward + facing * (0.2f / std::sqrt(mealkit::lengthSq(facing)));
            guard.forward = turned * (1.0f / std::sqrt(std::max(mealkit::lengthSq(turned), 0.0001f)));
        }
    }
    look();

    // ---- Seen from above
    demo.beginMain();
    const f32 px = ImGui::GetContentRegionAvail().x / kWide;
    const auto c = demo.canvas("##world", 0.0f, kDeep * px);
    if (c.hovered) aim = {c.mouse.x / px, 0, c.mouse.y / px};
    if (c.clicked) ai::emit(noises, player, 8.0f, kPlayerId, demo.tick()), demo.event("you whistle");
    const auto at = [&](Vec3 p) { return c(p.x * px, p.z * px); };
    const ImU32 text = ImGui::GetColorU32(ImGuiCol_Text), dim = ImGui::GetColorU32(ImGuiCol_TextDisabled), faint = ImGui::GetColorU32(ImGuiCol_TextDisabled, 0.4f);
    for (size_t i = 0; i < world->path.points.size(); ++i) c.draw->AddLine(at(world->path.points[i]), at(world->path.points[(i + 1) % world->path.points.size()]), faint);
    const ImU32 sight = guard.knows.visible ? IM_COL32(222, 92, 70, 70) : IM_COL32(230, 200, 90, 50);
    constexpr int kRays = 48;
    const f32 middle = std::atan2(eye.forward.z, eye.forward.x), spread = halfAngle * kPi / 180.0f;
    ImVec2 last;
    for (int i = 0; i <= kRays; ++i) { // what the walls leave of the cone
        const f32 a = middle + spread * (2.0f * static_cast<f32>(i) / kRays - 1.0f);
        const Vec3 ray{std::cos(a) * range, 0, std::sin(a) * range};
        mealkit::physics::RayHit hit;
        const f32 part = world->physics.castRay(eye.position, ray, hit) ? hit.fraction : 1.0f;
        const ImVec2 end = at(eye.position + ray * part);
        if (i) c.draw->AddTriangleFilled(at(eye.position), last, end, sight);
        last = end;
    }
    for (const Wall& w : kWalls) c.draw->AddRectFilled(at(w.center - w.half), at(w.center + w.half), demo.solid());
    for (const ai::Noise& n : noises.items)
        if (n.radius > 0.0f && demo.tick() - n.tick <= tuning.noiseTicks) c.draw->AddCircle(at(n.position), n.radius * px, IM_COL32(110, 190, 250, 160));
    ImVec2 from = at(guard.feet);
    for (u32 i = guard.route.next; i < guard.route.count; ++i) {
        c.draw->AddLine(from, at(guard.route.points[i]), dim, 1.5f);
        from = at(guard.route.points[i]);
    }
    if (ai::hasTarget(guard.knows)) {
        const ImVec2 p = at(guard.knows.lastKnown);
        c.draw->AddLine(ImVec2(p.x - 6, p.y - 6), ImVec2(p.x + 6, p.y + 6), IM_COL32(222, 92, 70, 255), 2.0f);
        c.draw->AddLine(ImVec2(p.x + 6, p.y - 6), ImVec2(p.x - 6, p.y + 6), IM_COL32(222, 92, 70, 255), 2.0f);
    }
    c.draw->AddCircleFilled(at(guard.feet), px * 0.4f, IM_COL32(222, 92, 70, 255));
    c.draw->AddLine(at(guard.feet), at(guard.feet + guard.forward * 0.9f), IM_COL32(222, 92, 70, 255), 3.0f);
    c.draw->AddCircleFilled(at(player), px * 0.4f, text);
    demo.endCanvas(c);
    demo.endMain();

    demo.beginSide();
    demo.section("What the guard thinks");
    for (u32 s = 0; s < kStates; ++s) {
        char words[48];
        std::snprintf(words, sizeof(words), "%s %d%s", kNames[s], guard.scores[s], s == guard.brain.state ? " (now)" : "");
        demo.bar(static_cast<f32>(guard.scores[s]) / 1000.0f, words);
    }
    ImGui::TextDisabled(guard.knows.visible ? "sees you" : ai::hasTarget(guard.knows) ? "remembers the red cross" : "knows nothing");
    demo.section("Settings");
    ImGui::PushItemWidth(-FLT_MIN);
    ImGui::SliderFloat("##range", &range, 2.0f, 20.0f, "sees %.0f m");
    ImGui::SliderFloat("##angle", &halfAngle, 10.0f, 175.0f, "%.0f degrees to each side");
    const auto ticks = [](const char* id, u32& value, u32 low, u32 high, const char* format) { ImGui::SliderScalar(id, ImGuiDataType_U32, &value, &low, &high, format); };
    ticks("##think", tuning.thinkTicks, 1, 60, "decides every %u ticks");
    ticks("##stay", tuning.minStayTicks, 0, 120, "keeps a state %u ticks");
    ticks("##forget", tuning.forgetTicks, 0, 300, "forgets after %u ticks");
    ImGui::PopItemWidth();
    demo.endSide();

    demo.lookFor({{"Move the mouse: you walk there. Step into the light", "Chase gets the highest score, and it takes over at the next decision."},
                  {"Hide behind a wall", "It searches where it last saw you (the cross), then forgets and goes back to its round."},
                  {"Click to whistle behind a wall", "It hears you without seeing you and walks around the wall."}});
    demo.events();
    demo.code("MEALKIT_FIELD(ai::Brain, brain, {}, \"Brain\");                  // state, with ai::Awareness, ai::Route, ai::Patrol\n"
              "\n"
              "ai::see(c.knows, eye, world.physics, c.id, c.body, candidates, count, tick, t.ai);\n"
              "ai::Chooser pick(c.brain.state);                                 // options in a fixed order\n"
              "pick.offer(kPatrol, 300);\n"
              "pick.offer(kChase, ai::Score().mul(visible).mul(near).done(2));\n"
              "if (ai::think(c.brain, pick, tick, t.ai)) onEnter(world, c);\n"
              "const Vec3 velocity = ai::follow(c.route, world.nav, world.navSearch, feet, budget, params);");
}
