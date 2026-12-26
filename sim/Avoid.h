#pragma once

#include "mealkit/core/Math.h"
#include "mealkit/sim/NavGrid.h"
#include "mealkit/sim/NavMesh.h"

#include <cmath>

// Local avoidance (docs/index.md "Avoiding each other"): paths go around walls, this goes around the other characters. It takes the
// direction `follow` returned and gives back one close to it that doesn't run into a neighbor within the next moments, and it pushes
// characters that stand inside each other apart. Nothing is stored: the answer depends only on this tick's positions and velocities.
// Uses only adds, multiplies, divides, compares and `sqrt`, a fixed list of directions and a fixed order, so every peer decides the same.
//
// Fill the neighbor list once per tick, before any AI moves, in Pool id order, and give the same list to every AI: then the result
// doesn't depend on which AI is asked first either.
namespace ai {

using mealkit::f32;
using mealkit::u32;
using mealkit::Vec3;

inline constexpr u32 kMaxAvoid = 8; // neighbors one AI looks at (the nearest ones)

// One character others walk around (AI, player, or anything else that stands or moves on the ground)
struct Neighbor {
    u32 id = 0;          // the game's id for it (nonzero)
    Vec3 position;       // feet
    Vec3 velocity;       // m/s
    f32 radius = 0.45f;  // const-ok: default, the game sets each one's own (m)
};

// Distances and limits of one avoider (game tuning).
struct AvoidParams {
    f32 radius = 0.45f;    // const-ok: default, game tuning sets it; the AI's own radius (m)
    f32 space = 0.1f;      // const-ok: default, game tuning sets it; gap kept on top of the two radii (m)
    f32 lookAhead = 1.5f;  // const-ok: default, game tuning sets it; collisions later than this don't matter yet (seconds)
    f32 speed = 1.0f;      // m/s the AI walks when the wish has length 1 (1 when the wish already is in m/s)
    f32 height = 1.5f;     // const-ok: default, game tuning sets it; neighbors farther above or below are on another floor (m)
};

namespace detail {

// Seconds until two circles `sum` apart touch, when the other one is at `to` and this one moves by `rel` relative to it. `limit` when
// they don't within that time. For circles that don't touch yet. XZ plane only.
inline f32 timeToHit(Vec3 to, Vec3 rel, f32 sum, f32 limit) {
    const f32 closing = to.x * rel.x + to.z * rel.z;
    if (closing <= 0.0f) return limit; // moving apart
    const f32 c = to.x * to.x + to.z * to.z - sum * sum;
    const f32 a = rel.x * rel.x + rel.z * rel.z;
    const f32 disc = closing * closing - a * c;
    if (disc < 0.0f) return limit; // passes by
    const f32 t = c / (closing + std::sqrt(disc)); // the smaller root, in the form that doesn't cancel digits
    return t < limit ? t : limit;
}

// `canStand(feet)`: false where a step would leave the walkable ground. Never asked about the wish itself: that is the path's business.
template <class CanStandFn>
inline Vec3 avoidWith(Vec3 wish, u32 self, Vec3 feet, Vec3 velocity, const Neighbor* neighbors, u32 count, const AvoidParams& p,
                      u32 target, CanStandFn&& canStand) {
    const f32 wishLen = std::sqrt(wish.x * wish.x + wish.z * wish.z);

    constexpr f32 kStanding = 0.1f; // const-ok: algorithm threshold, slower than this (m/s) counts as standing

    // The nearest neighbors that can matter within lookAhead, nearest first (on a tie the one earlier in the list), and the push out of
    // the ones that are too close
    struct Near {
        Vec3 to;       // from this AI to it, XZ
        Vec3 velocity;
        f32 sum;       // distance to keep between the centers
        f32 dist2;
        bool walks;
    };
    Near near[kMaxAvoid];
    u32 nearCount = 0;
    Vec3 push{};
    for (u32 i = 0; i < count; ++i) {
        const Neighbor& n = neighbors[i];
        if (n.id == 0 || n.id == self || n.id == target) continue;
        const f32 dy = n.position.y - feet.y;
        if (dy > p.height || dy < -p.height) continue;
        const Vec3 to{n.position.x - feet.x, 0.0f, n.position.z - feet.z};
        const f32 dist2 = mealkit::lengthSq(to), sum = p.radius + n.radius + p.space;
        const f32 theirSpeed = std::sqrt(n.velocity.x * n.velocity.x + n.velocity.z * n.velocity.z);
        const f32 reach = sum + (wishLen * p.speed + theirSpeed) * p.lookAhead;
        if (dist2 > reach * reach) continue;
        if (dist2 < sum * sum) { // too close: away from it, harder the deeper (length 1 when the centers meet)
            const f32 dist = std::sqrt(dist2);
            // Exactly on top of each other there is no direction: the lower id goes one way, the higher one the other
            const Vec3 away = dist > 0.0f ? to / -dist : Vec3{self < n.id ? 1.0f : -1.0f, 0.0f, 0.0f};
            push += away * ((sum - dist) / sum);
        }
        if (nearCount == kMaxAvoid && dist2 >= near[kMaxAvoid - 1].dist2) continue;
        u32 at = nearCount < kMaxAvoid ? nearCount++ : kMaxAvoid - 1;
        for (; at > 0 && dist2 < near[at - 1].dist2; --at) near[at] = near[at - 1];
        near[at] = {to, {n.velocity.x, 0.0f, n.velocity.z}, sum, dist2, theirSpeed > kStanding};
    }
    if (nearCount == 0) return wish;

    // What it would like to do: the wish plus the push, no longer than the longer of the two (and the push never longer than 1)
    f32 pushLen = std::sqrt(mealkit::lengthSq(push));
    if (pushLen > 1.0f) {
        push = push / pushLen;
        pushLen = 1.0f;
    }
    // A push over an edge is dropped
    if (pushLen > 0.0f && !canStand(feet + push * (p.radius / pushLen))) {
        push = {};
        pushLen = 0.0f;
    }
    if (wishLen <= 0.0f) return push; // standing: only makes room
    Vec3 desired{wish.x + push.x, 0.0f, wish.z + push.z};
    const f32 desiredLen = std::sqrt(mealkit::lengthSq(desired)), most = wishLen > pushLen ? wishLen : pushLen;
    if (desiredLen > most) desired = desired * (most / desiredLen);

    // Tries the desired direction, then ones turned away from the wish more and more (right before left: two that meet head-on both
    // step to their right), at full and half speed, then standing still. The cheapest wins, on a tie the first one tried.
    struct Turn {
        f32 cos, sin;
    };
    static constexpr Turn kTurns[] = {
        {0.965926f, 0.258819f}, // const-ok: 15 degrees
        {0.866025f, 0.5f},      // const-ok: 30 degrees
        {0.707107f, 0.707107f}, // const-ok: 45 degrees
        {0.5f, 0.866025f},      // const-ok: 60 degrees
        {0.0f, 1.0f},           // 90 degrees
        {-0.5f, 0.866025f},     // const-ok: 120 degrees
    };
    constexpr f32 kHitCost = 2.5f;    // const-ok: algorithm weight, a hit right now against the progress lost by turning away (1)
    constexpr f32 kPressCost = 6.0f;  // const-ok: algorithm weight, walking straight into one it already touches
    constexpr f32 kStopCost = 0.35f;  // const-ok: algorithm weight, standing solves nothing when the other one waits too: a step aside comes first
    constexpr f32 kChangeCost = 0.3f; // const-ok: algorithm weight, keeps the way it already goes so it doesn't swing between two sides

    Vec3 best{};
    f32 bestCost = 0.0f;
    bool found = false, free = false;
    const auto consider = [&](Vec3 v, bool checkGround) {
        const Vec3 real = v * p.speed;
        const Vec3 change = real - Vec3{velocity.x, 0.0f, velocity.z};
        // Progress lost: 0 for the desired direction, 1 for stepping straight aside, more for walking back
        f32 cost = 1.0f - mealkit::dot(v, desired) / (wishLen * wishLen);
        if (mealkit::lengthSq(v) <= 0.0f) cost += kStopCost;
        cost += kChangeCost * std::sqrt(mealkit::lengthSq(change)) / (wishLen * p.speed);
        if (found && cost >= bestCost) return; // can't win whatever it hits
        f32 hit = p.lookAhead, press = 0.0f;
        for (u32 i = 0; i < nearCount; ++i) {
            if (near[i].dist2 <= near[i].sum * near[i].sum) { // touching: what counts is not to walk into it; along it and away are fine
                f32 into = near[i].dist2 > 0.0f ? mealkit::dot(v, near[i].to) / std::sqrt(near[i].dist2) : 0.0f;
                const f32 bodies = near[i].sum - p.space;
                if (into > 0.0f && near[i].dist2 < bodies * bodies) into = wishLen; // the gap is used up: not even at a slant
                if (into > press) press = into;
                continue;
            }
            // One that walks steps aside too, so each takes half of the turn: twice the new velocity minus the current one. One that
            // stands doesn't, so the whole turn is this AI's.
            const Vec3 rel = (near[i].walks ? real * 2.0f - Vec3{velocity.x, 0.0f, velocity.z} : real) - near[i].velocity;
            hit = timeToHit(near[i].to, rel, near[i].sum, hit);
        }
        cost += kHitCost * (1.0f - hit / p.lookAhead) + kPressCost * press / wishLen;
        if (found && cost >= bestCost) return;
        if (checkGround && !canStand(feet + v * (p.radius / std::sqrt(mealkit::lengthSq(v))))) return;
        best = v;
        bestCost = cost;
        free = hit >= p.lookAhead && press <= 0.0f;
        found = true;
    };
    if (p.lookAhead <= 0.0f || p.speed <= 0.0f) return desired; // only the push
    consider(desired, false);
    if (free) return desired;
    for (const Turn& t : kTurns) {
        const Vec3 right{wish.x * t.cos + wish.z * t.sin, 0.0f, wish.z * t.cos - wish.x * t.sin};
        const Vec3 left{wish.x * t.cos - wish.z * t.sin, 0.0f, wish.z * t.cos + wish.x * t.sin};
        consider(right, true);
        consider(left, true);
        consider(right * 0.5f, true);
        consider(left * 0.5f, true);
    }
    consider(desired * 0.5f, false);
    consider({}, false);
    return best;
}

} // namespace detail

// The direction to walk instead of `wish` (what `follow` returned): the same length or shorter, on the XZ plane, around the neighbors.
// Without a neighbor near it returns `wish` unchanged. `self` = the AI's own id in the list (skipped), `velocity` = how it moves now
// (m/s), `target` = an id not to avoid, the one it walks up to (0 = none). A zero wish stays zero unless someone stands too close.
inline Vec3 avoid(Vec3 wish, u32 self, Vec3 feet, Vec3 velocity, const Neighbor* neighbors, u32 count, const AvoidParams& p,
                  u32 target = 0) {
    return detail::avoidWith(wish, self, feet, velocity, neighbors, count, p, target, [](Vec3) { return true; });
}

// The same on a nav grid: never steps aside to where the grid has no floor (a wall, a ledge). An AI that is off the grid already may
// go anywhere.
inline Vec3 avoid(Vec3 wish, u32 self, Vec3 feet, Vec3 velocity, const Neighbor* neighbors, u32 count, const AvoidParams& p,
                  const mealkit::sim::NavGrid& grid, u32 target = 0) {
    const auto onGrid = [&](Vec3 at) { return grid.nearest(at, 0) != mealkit::sim::NavGrid::kNone; };
    return detail::avoidWith(wish, self, feet, velocity, neighbors, count, p, target,
                             [&](Vec3 at) { return grid.empty() || onGrid(at) || !onGrid(feet); });
}

// The same on a navmesh.
inline Vec3 avoid(Vec3 wish, u32 self, Vec3 feet, Vec3 velocity, const Neighbor* neighbors, u32 count, const AvoidParams& p,
                  const mealkit::sim::NavMesh& mesh, u32 target = 0) {
    const auto onMesh = [&](Vec3 at) {
        mealkit::sim::NavVert on;
        return mesh.locate(at, on, 1.0f, 0.0f) != mealkit::sim::NavMesh::kNone;
    };
    return detail::avoidWith(wish, self, feet, velocity, neighbors, count, p, target,
                             [&](Vec3 at) { return mesh.empty() || onMesh(at) || !onMesh(feet); });
}

} // namespace ai
