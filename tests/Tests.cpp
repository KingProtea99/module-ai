// AI module tests: utility curves and scores, brain switching, sight cone and line of sight, hearing, memory, nav route following,
// local avoidance.
#include "ai/sim/Avoid.h"
#include "ai/sim/Patrol.h"
#include "ai/sim/Perception.h"
#include "ai/sim/Route.h"
#include "ai/sim/Utility.h"
#include "ai/sim/Debug.h"

#include "mealkit/core/DetMath.h"
#include "mealkit/core/Hash.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

static int g_failed = 0;
#define CHECK(x)                                                                                                       \
    do {                                                                                                               \
        if (!(x)) {                                                                                                    \
            std::printf("%s(%d): FAIL %s\n", __FILE__, __LINE__, #x);                                                  \
            ++g_failed;                                                                                                \
        }                                                                                                              \
    } while (0)

using namespace ai;
using mealkit::Vec3;

namespace {

void testUtility() {
    CHECK(normalize(50, 0, 100) == 500 && normalize(-5, 0, 100) == 0 && normalize(500, 0, 100) == 1000 && normalize(5, 9, 9) == 0);
    CHECK(response(Curve::Linear, 300) == 300 && response(Curve::Quadratic, 500) == 250 && response(Curve::Inverse, 300) == 700);
    CHECK(response(Curve::InverseQuadratic, 500) == 250 && response(Curve::Step, 499, 500) == 0 && response(Curve::Step, 500, 500) == 1000);
    CHECK(response(Curve::Linear, 5000) == 1000 && response(Curve::Linear, -5) == 0);

    // Product: any zero rules the option out; compensation keeps many considerations comparable
    CHECK(Score().mul(500).mul(0).done(2) == 0);
    CHECK(Score().mul(500).done(1) == 500);
    const i32 two = Score().mul(500).mul(500).done(2);
    CHECK(two > 250 && two < 500); // 250 before compensation
    CHECK(Score().mul(1000).mul(1000).done(2) == 1000);

    // The first offered option wins a tie
    Chooser c(0);
    c.offer(3, 400);
    c.offer(5, 400);
    c.offer(7, 100);
    CHECK(c.best == 3 && c.bestScore == 400 && c.currentScore == 0);
    CHECK(Chooser(9).best == Chooser::kNone);
}

void testBrain() {
    Tuning t;
    t.thinkTicks = 10;
    t.minStayTicks = 30;
    t.switchMargin = 100;
    Brain b;
    enter(b, 1, 0);
    CHECK(b.state == 1 && b.previous == 0 && stateTicks(b, 12) == 12);

    auto decide = [&](u32 tick, i32 sCur, i32 sOther) {
        Chooser c(b.state);
        c.offer(1, b.state == 1 ? sCur : sOther);
        c.offer(2, b.state == 2 ? sCur : sOther);
        return think(b, c, tick, t);
    };
    CHECK(!decide(0, 300, 900));  // too early (this also spends the think timer)
    CHECK(!thinkReady(b, 9) && thinkReady(b, 10));
    CHECK(!decide(10, 300, 900)); // 10 ticks in the state < minStay 30
    CHECK(!decide(20, 300, 900));
    CHECK(decide(30, 300, 900) && b.state == 2 && b.previous == 1 && b.enteredTick == 30);
    CHECK(!decide(40, 900, 1000)); // minStay not over again (10 ticks)
    CHECK(!decide(50, 900, 1000));
    CHECK(decide(60, 900, 1000) && b.state == 1); // 1000 >= 900 + margin 100
}

void testBrainMargin() {
    Tuning t;
    t.thinkTicks = 1;
    t.minStayTicks = 0;
    t.switchMargin = 100;
    Brain b;
    enter(b, 1, 0);
    Chooser c(1);
    c.offer(1, 500);
    c.offer(2, 599);
    CHECK(!think(b, c, 5, t) && b.state == 1);
    Chooser d(1);
    d.offer(1, 500);
    d.offer(2, 600);
    CHECK(think(b, d, 6, t) && b.state == 2);
}

void testCone() {
    Eye e;
    e.position = {0.0f, 1.0f, 0.0f};
    e.forward = {0.0f, 0.0f, 1.0f};
    e.range = 10.0f;
    e.cosHalfFov = 0.5f; // 60° half angle
    CHECK(inCone(e, {0.0f, 1.0f, 5.0f}));          // straight ahead
    CHECK(inCone(e, {4.0f, 1.0f, 5.0f}));          // 38.7° off
    CHECK(inCone(e, {6.0f, 1.0f, 5.0f}));          // 50.2° off
    CHECK(!inCone(e, {8.0f, 1.0f, 2.0f}));         // 76° off
    CHECK(!inCone(e, {0.0f, 1.0f, -5.0f}));        // behind
    CHECK(!inCone(e, {0.0f, 1.0f, 11.0f}));        // out of range
    CHECK(inCone(e, {0.0f, 1.0f, 0.0f}));          // at the eye
    e.cosHalfFov = -1.0f;
    CHECK(inCone(e, {0.0f, 1.0f, -5.0f}));         // all around
    e.cosHalfFov = -0.5f;                           // 120° half angle
    CHECK(inCone(e, {5.0f, 1.0f, -1.0f}) && !inCone(e, {0.0f, 1.0f, -5.0f}));
}

void testSightAndHearing() {
    mealkit::physics::PhysicsWorld world;
    CHECK(world.init(64, 1));
    mealkit::physics::BodyDesc d;
    d.motion = mealkit::physics::Motion::Static;
    d.position = {0.0f, 1.0f, 5.0f};
    world.createBox({3.0f, 2.0f, 0.25f}, d); // a wall across z = 5, x -3..3
    world.optimize();

    Tuning t;
    t.forgetTicks = 100;
    t.noiseTicks = 30;
    Eye e;
    e.position = {0.0f, 1.0f, 0.0f};
    e.forward = {0.0f, 0.0f, 1.0f};
    e.range = 30.0f;
    e.cosHalfFov = 0.0f;

    CHECK(lineClear(world, {0.0f, 1.0f, 0.0f}, {0.0f, 1.0f, 3.0f}, mealkit::physics::kInvalidBody));
    CHECK(!lineClear(world, {0.0f, 1.0f, 0.0f}, {0.0f, 1.0f, 8.0f}, mealkit::physics::kInvalidBody));
    CHECK(lineClear(world, {8.0f, 1.0f, 0.0f}, {8.0f, 1.0f, 8.0f}, mealkit::physics::kInvalidBody)); // past the wall's end

    Candidate cs[3];
    cs[0] = {1, {0.0f, 1.0f, 8.0f}};   // behind the wall
    cs[1] = {2, {10.0f, 1.0f, 12.0f}}; // clear
    cs[2] = {3, {-10.0f, 1.0f, 12.0f}}; // clear, same distance as 2: the first (2) wins
    Awareness a;
    CHECK(see(a, e, world, 0, mealkit::physics::kInvalidBody, cs, 3, 100, t));
    CHECK(a.visible && a.target == 2 && a.knownTick == 100 && a.lastKnown.x == 10.0f);

    // The AI's own candidate id is skipped
    Awareness own;
    CHECK(!see(own, e, world, 2, mealkit::physics::kInvalidBody, &cs[1], 1, 100, t) && !hasTarget(own));

    // Out of sight: the memory stays for forgetTicks
    cs[1].position = {0.0f, 1.0f, -9.0f};
    cs[2].position = {0.0f, 1.0f, -9.0f};
    CHECK(!see(a, e, world, 0, mealkit::physics::kInvalidBody, cs, 3, 150, t));
    CHECK(!a.visible && a.target == 2 && a.lastKnown.x == 10.0f && hasTarget(a));
    CHECK(!see(a, e, world, 0, mealkit::physics::kInvalidBody, cs, 3, 200, t) && !hasTarget(a)); // 100 ticks later

    // Hearing: a ring of noises, the nearest one in reach that is recent and not the listener's own
    NoiseList list;
    emit(list, {10.0f, 0.0f, 0.0f}, 8.0f, 4, 100);
    emit(list, {3.0f, 0.0f, 0.0f}, 5.0f, 5, 100);
    Noise n;
    CHECK(hear(list, {0.0f, 0.0f, 0.0f}, 1.0f, 9, 110, t, n) && n.source == 5);   // nearest within reach
    CHECK(hear(list, {0.0f, 0.0f, 0.0f}, 1.0f, 5, 110, t, n) == false);            // own noise skipped, the far one is 10 > 8
    CHECK(hear(list, {0.0f, 0.0f, 0.0f}, 1.5f, 5, 110, t, n) && n.source == 4);    // better ears reach 12
    CHECK(!hear(list, {0.0f, 0.0f, 0.0f}, 1.0f, 9, 131, t, n));                    // too old
    for (u32 i = 0; i < kMaxNoises + 2; ++i) emit(list, {0.0f, 0.0f, 100.0f}, 1.0f, 6, 200); // overwrites the old ones
    CHECK(!hear(list, {0.0f, 0.0f, 0.0f}, 1.0f, 9, 205, t, n));

    Awareness b;
    NoiseList nl;
    emit(nl, {1.0f, 0.0f, 2.0f}, 3.0f, 7, 50);
    Noise first;
    CHECK(hear(nl, {1.0f, 0.0f, 2.0f}, 1.0f, 0, 50, t, first));
    notice(b, first, 60);
    CHECK(b.target == 7 && b.knownTick == 60 && b.lastKnown.z == 2.0f);
    b.visible = true;
    emit(nl, {9.0f, 0.0f, 9.0f}, 3.0f, 8, 61);
    Noise second;
    CHECK(hear(nl, {9.0f, 0.0f, 9.0f}, 1.0f, 0, 61, t, second));
    notice(b, second, 61);
    CHECK(b.target == 7); // sight is not overwritten by a noise
}

// The same walk on a navmesh: three quads in an L (the corner at (4, 4)); the route bends there and the walker arrives.
void testRouteNavMesh() {
    std::vector<mealkit::sim::NavVert> v;
    for (mealkit::i32 rr = 0; rr < 3; ++rr) {
        for (mealkit::i32 c = 0; c < 3; ++c) v.push_back({c * 4000, 0, rr * 4000});
    }
    mealkit::sim::NavMesh mesh;
    CHECK(mesh.init(v, {4, 4, 4}, {0, 1, 4, 3, 1, 2, 5, 4, 4, 5, 8, 7}));
    mealkit::sim::NavMeshSearch search;
    Route r;
    FollowParams p;
    p.speed = 1.0f;
    Vec3 pos{1.0f, 0.0f, 3.5f};
    setTarget(r, {7.0f, 0.0f, 7.5f});
    u32 b = 0;
    follow(r, mesh, search, pos, b, p);
    CHECK(r.repath && !hasPath(r)); // no budget: no search yet
    b = 1;
    follow(r, mesh, search, pos, b, p);
    CHECK(b == 0 && !r.repath && hasPath(r) && r.count == 2);
    CHECK(r.points[0].x == 4.0f && r.points[0].z == 4.0f);
    u32 steps = 0;
    for (; steps < 2000; ++steps) {
        u32 budget = 1;
        const Vec3 d = follow(r, mesh, search, pos, budget, p);
        if (mealkit::lengthSq(d) == 0.0f) break;
        pos = pos + d * 0.1f;
    }
    CHECK(steps < 2000);
    const mealkit::f32 dx = pos.x - 7.0f, dz = pos.z - 7.5f;
    CHECK(dx * dx + dz * dz < 4.0f);
    const mealkit::sim::NavMesh none;
    Route r2;
    setTarget(r2, {5.0f, 0.0f, 0.0f});
    u32 b2 = 1;
    const Vec3 straight = follow(r2, none, search, {0.0f, 0.0f, 0.0f}, b2, p);
    CHECK(straight.x > 0.99f && b2 == 1); // no mesh: straight for the target, no budget spent
}

void testRoute() {
    mealkit::physics::PhysicsWorld world;
    CHECK(world.init(64, 1));
    mealkit::physics::BodyDesc d;
    d.motion = mealkit::physics::Motion::Static;
    d.position = {0.0f, -0.5f, 0.0f};
    world.createBox({10.0f, 0.5f, 10.0f}, d);          // floor, top at y = 0
    d.position = {0.0f, 1.0f, 0.0f};
    world.createBox({0.25f, 1.0f, 6.0f}, d);           // a wall along z from -6 to 6 at x = 0
    world.optimize();
    mealkit::sim::NavBakeSettings s;
    const mealkit::sim::NavGrid grid = mealkit::sim::bakeNavGrid(world, {-10.0f, -1.0f, -10.0f}, {10.0f, 3.0f, 10.0f}, s);
    CHECK(!grid.empty());

    mealkit::sim::NavSearch search;
    Route r;
    FollowParams p;
    p.speed = 0.7f;
    Vec3 feet{-5.0f, 0.0f, 0.0f};
    setTarget(r, {5.0f, 0.0f, 0.0f});
    u32 budget = 0;
    Vec3 w = follow(r, grid, search, feet, budget, p);
    CHECK(r.repath && !hasPath(r));                   // no budget: no search yet, heads straight for the target
    CHECK(w.x > 0.69f && w.x < 0.71f);
    budget = 1;
    w = follow(r, grid, search, feet, budget, p);
    CHECK(budget == 0 && !r.repath && hasPath(r));
    CHECK(r.count >= 2 && w.z != 0.0f); // goes around the wall (its end is at z = 6), not through it

    // Walk it: each tick move along the returned direction, reach the target within a bounded number of steps
    u32 steps = 0;
    mealkit::Vec3 pos = feet;
    for (; steps < 2000; ++steps) {
        u32 b = 1;
        const Vec3 v = follow(r, grid, search, pos, b, p);
        if (mealkit::lengthSq(v) == 0.0f) break;
        pos = pos + v * 0.1f;
    }
    CHECK(steps < 2000);
    const f32 dx = pos.x - 5.0f, dz = pos.z;
    CHECK(dx * dx + dz * dz < 4.0f);

    // Same input, same output (hash of the stored route)
    Route r2;
    setTarget(r2, {5.0f, 0.0f, 0.0f});
    u32 b2 = 1;
    follow(r2, grid, search, feet, b2, p);
    Route r3;
    setTarget(r3, {5.0f, 0.0f, 0.0f});
    u32 b3 = 1;
    follow(r3, grid, search, feet, b3, p);
    CHECK(r2.count == r3.count && r2.points[0].x == r3.points[0].x && r2.points[0].z == r3.points[0].z);

    // A path cut short at kRoutePoints: the next search is asked for one waypoint before the end, and the walker never stands still
    // on the way (a grid-less follower can't search, so only the request and the direction are checked)
    {
        const mealkit::sim::NavGrid none;
        mealkit::sim::NavSearch noSearch;
        FollowParams fp;
        fp.speed = 1.0f;
        u32 noBudget = 0;
        const auto line = [](Route& route, Vec3 target, u32 count) {
            setTarget(route, target);
            route.repath = false;
            route.count = count;
            for (u32 i = 0; i < count; ++i) route.points[i] = {static_cast<f32>(i + 1), 0.0f, 0.0f};
        };
        Route longRoute;
        line(longRoute, {100.0f, 0.0f, 0.0f}, kRoutePoints);
        Vec3 at{};
        bool asked = false;
        u32 askedAt = 0, stillTicks = 0;
        for (u32 tick = 0; tick < 400 && !asked; ++tick) {
            const Vec3 v = follow(longRoute, none, noSearch, at, noBudget, fp);
            if (longRoute.repath) {
                asked = true;
                askedAt = longRoute.next;
            } else if (mealkit::lengthSq(v) == 0.0f) {
                ++stillTicks;
            }
            at = at + v * 0.25f;
        }
        CHECK(asked && askedAt == kRoutePoints - 1); // the last waypoint is still ahead
        CHECK(stillTicks == 0);
        // A target within stopDistance of the end asks for nothing
        Route nearRoute;
        line(nearRoute, {static_cast<f32>(kRoutePoints) + 0.5f, 0.0f, 0.0f}, kRoutePoints);
        Vec3 there{static_cast<f32>(kRoutePoints) - 1.0f, 0.0f, 0.0f};
        follow(nearRoute, none, noSearch, there, noBudget, fp);
        CHECK(!nearRoute.repath);
        // A complete path (shorter than kRoutePoints) never asks
        Route complete;
        line(complete, {100.0f, 0.0f, 0.0f}, 3);
        Vec3 c{};
        for (u32 tick = 0; tick < 100 && hasPath(complete); ++tick) c = c + follow(complete, none, noSearch, c, noBudget, fp) * 0.25f;
        CHECK(!complete.repath);
    }
}


// A straight 10 m path along x (millimeter distances), standing in for scene::ScenePath
struct TestPath {
    bool closed = false;
    u32 length = 10000;
    bool valid() const { return true; }
};
Vec3 pathPoint(const TestPath& p, u32 mm) { return {static_cast<f32>(mm < p.length ? mm : p.length) / 1000.0f, 0.0f, 0.0f}; }
u32 pathClosest(const TestPath&, Vec3 at) { return static_cast<u32>(at.x * 1000.0f); }

void testPatrol() {
    TestPath open;
    Patrol p;
    PatrolParams params;
    params.stepMm = 4000;
    params.reach = 0.5f;
    Vec3 feet{2.0f, 0.0f, 1.0f};
    Vec3 goal = patrolTarget(p, open, feet, params); // starts at the closest point (2 m) and, being there in x but 1 m off in z, keeps it
    CHECK(p.started && p.distance == 2000 && goal.x == 2.0f);
    feet = {2.0f, 0.0f, 0.0f};
    goal = patrolTarget(p, open, feet, params); // reached: the carrot moves on by 4 m
    CHECK(p.distance == 6000 && goal.x == 6.0f);
    feet = {6.0f, 0.0f, 0.0f};
    patrolTarget(p, open, feet, params); // 10 m: the end, turns around
    CHECK(p.distance == 10000 && p.backward);
    feet = {10.0f, 0.0f, 0.0f};
    goal = patrolTarget(p, open, feet, params);
    CHECK(p.distance == 6000 && p.backward && goal.x == 6.0f);
    p.distance = 3000;
    patrolTarget(p, open, {3.0f, 0.0f, 0.0f}, params);
    CHECK(p.distance == 0 && !p.backward); // within a step of the start: stops at it and turns around...
    patrolTarget(p, open, {0.0f, 0.0f, 0.0f}, params);
    CHECK(p.distance == 4000 && !p.backward); // ...then walks forward again

    TestPath loop;
    loop.closed = true;
    Patrol q;
    q.started = true;
    q.distance = 8000;
    patrolTarget(q, loop, {8.0f, 0.0f, 0.0f}, params);
    CHECK(q.distance == 2000); // wraps around

    // Same input, same carrot
    Patrol a, b;
    for (int i = 0; i < 20; ++i) {
        const Vec3 at = pathPoint(open, a.distance);
        patrolTarget(a, open, at, params);
        patrolTarget(b, open, pathPoint(open, b.distance), params);
    }
    CHECK(a.distance == b.distance && a.backward == b.backward);
}

// A few walkers that each head straight for a goal; moved together after all of them decided, like a game's tick.
struct Walkers {
    std::vector<Neighbor> all;
    std::vector<Vec3> goals;
    AvoidParams params;
    f32 closest = 1000.0f; // smallest gap between two bodies so far (negative = overlapping)

    void add(Vec3 from, Vec3 to, f32 radius = 0.45f) {
        Neighbor n;
        n.id = static_cast<u32>(all.size()) + 1;
        n.position = from;
        n.radius = radius;
        all.push_back(n);
        goals.push_back(to);
    }
    Vec3 wish(u32 i) const {
        const Vec3 d = goals[i] - all[i].position;
        const f32 len = std::sqrt(mealkit::lengthSq(d));
        return len > 0.2f ? d / len : Vec3{};
    }
    // Ticks (30 per second) at 2 m/s until everyone arrived; `limit` when they never do. avoiding = false walks straight on.
    u32 run(u32 limit, bool avoiding = true) {
        params.speed = 2.0f;
        for (u32 tick = 0; tick < limit; ++tick) {
            bool moving = false;
            std::vector<Vec3> steps;
            for (u32 i = 0; i < all.size(); ++i) {
                const Vec3 w = wish(i);
                moving = moving || mealkit::lengthSq(w) > 0.0f;
                steps.push_back(avoiding ? avoid(w, all[i].id, all[i].position, all[i].velocity, all.data(), static_cast<u32>(all.size()), params) : w);
            }
            if (!moving) return tick;
            for (u32 i = 0; i < all.size(); ++i) {
                all[i].velocity = steps[i] * params.speed;
                all[i].position += all[i].velocity / 30.0f;
            }
            for (u32 i = 0; i < all.size(); ++i) {
                for (u32 k = i + 1; k < all.size(); ++k) {
                    const f32 gap = mealkit::length(all[i].position - all[k].position) - all[i].radius - all[k].radius;
                    if (gap < closest) closest = gap;
                }
            }
        }
        return limit;
    }
    mealkit::u64 hash() const {
        mealkit::Hasher h;
        for (const Neighbor& n : all) {
            h.add(n.position.x);
            h.add(n.position.z);
        }
        return h.value;
    }
};

bool same(Vec3 a, Vec3 b) { return a.x == b.x && a.y == b.y && a.z == b.z; }

void testAvoidRules() {
    AvoidParams p;
    const Vec3 ahead{0.0f, 0.0f, 1.0f};
    const Vec3 at{};
    Neighbor n[2];
    n[0].id = 1; // the AI itself
    n[1].id = 2;

    // Nothing near, only itself, or its own target: the wish comes back untouched
    CHECK(same(avoid(ahead, 1, at, ahead, nullptr, 0, p), ahead));
    n[1].position = {0.0f, 0.0f, 30.0f};
    CHECK(same(avoid(ahead, 1, at, ahead, n, 2, p), ahead));
    n[1].position = {0.0f, 0.0f, 1.5f};
    CHECK(same(avoid(ahead, 1, at, ahead, n, 2, p, 2), ahead));
    // On another floor, behind, or walking ahead at the same speed: nothing to avoid
    n[1].position = {0.0f, 3.0f, 1.5f};
    CHECK(same(avoid(ahead, 1, at, ahead, n, 2, p), ahead));
    n[1].position = {0.0f, 0.0f, -1.5f};
    CHECK(same(avoid(ahead, 1, at, ahead, n, 2, p), ahead));
    n[1].position = {0.0f, 0.0f, 1.5f};
    n[1].velocity = ahead;
    CHECK(same(avoid(ahead, 1, at, ahead, n, 2, p), ahead));

    // Someone stands in the way: steps to the right (left-handed: forward z, right x), never faster than asked
    n[1].velocity = {};
    const Vec3 around = avoid(ahead, 1, at, ahead, n, 2, p);
    CHECK(around.x > 0.1f && mealkit::lengthSq(around) <= 1.0001f && around.y == 0.0f);
    // A bit to the right of the way: passes on the left
    n[1].position = {0.4f, 0.0f, 1.5f};
    CHECK(avoid(ahead, 1, at, ahead, n, 2, p).x < -0.1f);

    // Standing: stays unless someone is too close, then makes room
    n[1].position = {1.5f, 0.0f, 0.0f};
    CHECK(same(avoid({}, 1, at, {}, n, 2, p), {}));
    n[1].position = {0.6f, 0.0f, 0.0f};
    const Vec3 room = avoid({}, 1, at, {}, n, 2, p);
    CHECK(room.x < 0.0f && room.x >= -1.0f && room.z == 0.0f);
    // Exactly on top of each other: the two go opposite ways
    n[1].position = {};
    const Vec3 a = avoid({}, 1, at, {}, n, 2, p), b = avoid({}, 2, at, {}, n, 2, p);
    CHECK(a.x == 1.0f && b.x == -1.0f);

    // lookAhead 0: only the push is left
    p.lookAhead = 0.0f;
    n[1].position = {0.0f, 0.0f, 1.5f};
    CHECK(same(avoid(ahead, 1, at, ahead, n, 2, p), ahead));
}

void testAvoidWalks() {
    // Head-on: without avoidance they walk through each other, with it they pass and both arrive
    Walkers straight, pair;
    for (Walkers* w : {&straight, &pair}) {
        w->add({0.0f, 0.0f, -5.0f}, {0.0f, 0.0f, 5.0f});
        w->add({0.0f, 0.0f, 5.0f}, {0.0f, 0.0f, -5.0f});
    }
    CHECK(straight.run(600, false) < 600 && straight.closest < -0.7f);
    const u32 pairTicks = pair.run(600);
    CHECK(pairTicks < 220 && pair.closest > -0.02f); // 10 m at 2 m/s is 150 ticks

    // Crossing at a right angle
    Walkers cross;
    cross.add({0.0f, 0.0f, -5.0f}, {0.0f, 0.0f, 5.0f});
    cross.add({-5.0f, 0.0f, 0.0f}, {5.0f, 0.0f, 0.0f});
    const u32 crossTicks = cross.run(600);
    CHECK(crossTicks < 220 && cross.closest > -0.02f);

    // Someone who stands in the way and has nowhere to go
    Walkers block;
    block.add({0.0f, 0.0f, -5.0f}, {0.0f, 0.0f, 5.0f});
    block.add({0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f});
    const u32 blockTicks = block.run(600);
    CHECK(blockTicks < 220 && block.closest > -0.02f);

    // Ten on a circle, each to the opposite side: everyone arrives; the same run gives the same bits, and the order of asking can't matter
    // because all of them read the same list
    const auto circle = [](Walkers& w) {
        for (u32 i = 0; i < 10; ++i) {
            const f32 angle = static_cast<f32>(i) * mealkit::kDetPi / 5.0f;
            const Vec3 from{mealkit::detCos(angle) * 6.0f, 0.0f, mealkit::detSin(angle) * 6.0f};
            w.add(from, -from);
        }
    };
    Walkers ring, again;
    circle(ring);
    circle(again);
    const u32 ringTicks = ring.run(1500);
    CHECK(ringTicks < 600 && ring.closest > -0.15f);
    CHECK(again.run(1500) == ringTicks && again.hash() == ring.hash());

    // Six dropped on one spot spread out until nobody overlaps
    Walkers pile;
    for (u32 i = 0; i < 6; ++i) pile.add({}, {});
    pile.params.speed = 2.0f;
    for (u32 tick = 0; tick < 300; ++tick) {
        std::vector<Vec3> steps;
        for (const Neighbor& n : pile.all) steps.push_back(avoid({}, n.id, n.position, n.velocity, pile.all.data(), 6, pile.params));
        for (u32 i = 0; i < 6; ++i) pile.all[i].position += steps[i] * (pile.params.speed / 30.0f);
    }
    f32 pileGap = 1000.0f;
    for (u32 i = 0; i < 6; ++i) {
        for (u32 k = i + 1; k < 6; ++k) pileGap = std::min(pileGap, mealkit::length(pile.all[i].position - pile.all[k].position) - 0.9f);
    }
    CHECK(pileGap > -0.02f);
}

// Stepping aside stays on the walkable ground: a grid strip 2 cells wide, and the same strip as a navmesh
void testAvoidGround() {
    mealkit::sim::NavGrid grid;
    grid.origin = {-0.5f, 0.0f, 0.0f};
    grid.cellSize = 0.5f;
    grid.width = 2;
    grid.depth = 20;
    grid.layers = 1;
    grid.height.assign(grid.nodeCount(), 0.0f);
    grid.flags.assign(grid.nodeCount(), mealkit::sim::NavGrid::kWalkable);
    mealkit::sim::NavMesh mesh;
    CHECK(mesh.init({{-500, 0, 0}, {500, 0, 0}, {500, 0, 10000}, {-500, 0, 10000}}, {4}, {0, 1, 2, 3}));

    AvoidParams p;
    const Vec3 ahead{0.0f, 0.0f, 1.0f};
    const Vec3 at{0.3f, 0.0f, 3.0f}; // close to the right edge
    Neighbor n;
    n.id = 2;
    n.position = {0.3f, 0.0f, 4.4f};
    CHECK(avoid(ahead, 1, at, ahead, &n, 1, p).x > 0.1f); // knows no ground: right, over the edge
    const Vec3 onGrid = avoid(ahead, 1, at, ahead, &n, 1, p, grid), onMesh = avoid(ahead, 1, at, ahead, &n, 1, p, mesh);
    CHECK(onGrid.x < -0.1f && onMesh.x < -0.1f);
    // No push over the edge either, but one along the strip stays
    n.position = {0.0f, 0.0f, 3.0f};
    CHECK(avoid({}, 1, at, {}, &n, 1, p).x > 0.0f);
    CHECK(same(avoid({}, 1, at, {}, &n, 1, p, grid), {}) && same(avoid({}, 1, at, {}, &n, 1, p, mesh), {}));
    n.position = {0.3f, 0.0f, 3.5f};
    CHECK(avoid({}, 1, at, {}, &n, 1, p, grid).z < 0.0f && avoid({}, 1, at, {}, &n, 1, p, mesh).z < 0.0f);
    // Off the ground already: free to go anywhere. Without a grid or mesh: as without ground.
    const Vec3 outside{0.8f, 0.0f, 3.0f};
    n.position = {0.5f, 0.0f, 3.0f};
    CHECK(avoid({}, 1, outside, {}, &n, 1, p, grid).x > 0.0f && avoid({}, 1, outside, {}, &n, 1, p, mesh).x > 0.0f);
    CHECK(avoid({}, 1, at, {}, &n, 1, p, mealkit::sim::NavGrid{}).x < 0.0f && avoid({}, 1, at, {}, &n, 1, p, mealkit::sim::NavMesh{}).x < 0.0f);
}

// follow + avoid: five start side by side behind a wall and chase one target around it. All get to it, no two bodies overlap, and nobody
// leaves the grid (the wall is part of it).
void testAvoidRoute() {
    mealkit::physics::PhysicsWorld world;
    CHECK(world.init(64, 1));
    mealkit::physics::BodyDesc d;
    d.motion = mealkit::physics::Motion::Static;
    d.position = {0.0f, -0.5f, 0.0f};
    world.createBox({12.0f, 0.5f, 12.0f}, d);
    d.position = {0.0f, 1.0f, 0.0f};
    world.createBox({0.25f, 1.0f, 6.0f}, d);
    world.optimize();
    const mealkit::sim::NavGrid grid = mealkit::sim::bakeNavGrid(world, {-12.0f, -1.0f, -12.0f}, {12.0f, 3.0f, 12.0f}, {});
    mealkit::sim::NavSearch search;

    constexpr u32 kChasers = 5, kTargetId = 99;
    const auto chase = [&](std::vector<Neighbor>& all, f32& closest, bool& onGrid) {
        Route routes[kChasers];
        all.clear();
        for (u32 i = 0; i < kChasers; ++i) {
            Neighbor n;
            n.id = i + 1;
            n.position = {-5.0f, 0.0f, static_cast<f32>(i) * 1.2f - 2.4f};
            all.push_back(n);
            setTarget(routes[i], {5.0f, 0.0f, 0.0f});
        }
        Neighbor player;
        player.id = kTargetId;
        player.position = {5.0f, 0.0f, 0.0f};
        all.push_back(player);
        FollowParams fp;
        fp.stopDistance = 1.2f;
        AvoidParams ap;
        ap.speed = 3.0f;
        closest = 1000.0f;
        onGrid = true;
        for (u32 tick = 0; tick < 450; ++tick) {
            u32 budget = kChasers;
            Vec3 steps[kChasers];
            for (u32 i = 0; i < kChasers; ++i) {
                const Vec3 wish = follow(routes[i], grid, search, all[i].position, budget, fp);
                steps[i] = avoid(wish, all[i].id, all[i].position, all[i].velocity, all.data(), kChasers + 1, ap, grid, kTargetId);
            }
            for (u32 i = 0; i < kChasers; ++i) {
                all[i].velocity = steps[i] * ap.speed;
                all[i].position += all[i].velocity / 30.0f;
                onGrid = onGrid && grid.nearest(all[i].position, 1) != mealkit::sim::NavGrid::kNone;
            }
            for (u32 i = 0; i < kChasers; ++i) {
                for (u32 k = i + 1; k < kChasers; ++k) closest = std::min(closest, mealkit::length(all[i].position - all[k].position) - 0.9f);
            }
        }
    };
    std::vector<Neighbor> all, again;
    f32 closest = 0.0f;
    bool onGrid = false;
    chase(all, closest, onGrid);
    CHECK(closest > -0.02f && onGrid);
    f32 farthest = 0.0f;
    for (u32 i = 0; i < kChasers; ++i) farthest = std::max(farthest, mealkit::length(all[i].position - all[kChasers].position));
    CHECK(farthest < 3.0f);
    chase(again, closest, onGrid);
    bool equal = true;
    for (u32 i = 0; i < kChasers; ++i) equal = equal && same(all[i].position, again[i].position) && same(all[i].velocity, again[i].velocity);
    CHECK(equal);
}

} // namespace

int main() {
    testUtility();
    testBrain();
    testBrainMargin();
    testCone();
    testSightAndHearing();
    testRoute();
    testRouteNavMesh();
    testPatrol();
    testAvoidRules();
    testAvoidWalks();
    testAvoidGround();
    testAvoidRoute();
    drawAvoid({}, {0.0f, 0.0f, 1.0f}, {1.0f, 0.0f, 0.0f});
    if (g_failed == 0) std::printf("ai_tests: all passed\n");
    return g_failed == 0 ? 0 : 1;
}
