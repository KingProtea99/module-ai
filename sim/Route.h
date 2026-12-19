#pragma once

#include "mealkit/core/Math.h"
#include "mealkit/core/Reflect.h"
#include "mealkit/sim/NavGrid.h"
#include "mealkit/sim/NavMesh.h"

#include <cmath>

// Walking to a point along the engine's nav grid (mealkit/sim/NavGrid.h) or navmesh (mealkit/sim/NavMesh.h, baked in integer millimeters)
// (docs/CODING_MODEL.md "Pathfinding"): a stored path of waypoints
// that is searched when the target changes and re-searched when it ran out before the target. The grid or mesh and the search scratch are the game's
// (not state); the path is. Searches per tick are limited by a budget the game passes in and spends in controller order.
namespace ai {

using mealkit::f32;
using mealkit::u32;
using mealkit::Vec3;

inline constexpr u32 kRoutePoints = 16; // waypoints kept (a longer path is re-searched from its end)

MEALKIT_STRUCT(Route) {
    MEALKIT_FIELD(Vec3, target, {}, "Target (feet)");
    MEALKIT_FIELD(bool, repath, false, "Waiting for a search");
    MEALKIT_ARRAY(Vec3, kRoutePoints, points, "Waypoints");
    MEALKIT_FIELD(u32, count, 0, "Waypoints");
    MEALKIT_FIELD(u32, next, 0, "Next waypoint");
};

// Walk to `target` (feet position). Clears the old path.
inline void setTarget(Route& r, Vec3 target) {
    r.target = target;
    r.repath = true;
    r.count = r.next = 0;
}

inline bool hasPath(const Route& r) { return r.next < r.count; }

// Distances and limits of one follower (game tuning).
struct FollowParams {
    f32 reach = 0.5f;        // a waypoint closer than this counts as reached (m)
    f32 stopDistance = 1.0f; // without a path, stop this close to the target (m)
    f32 waypointStop = 0.1f; // const-ok: default, with a path stop steering within this of the last waypoint (m)
    f32 speed = 1.0f;        // length of the returned direction
    u32 maxExpand = 4096;    // nav cells one search may look at
};

// One tick of following on a nav grid: runs a pending search when the budget allows (budget--), then returns the direction to walk, a unit vector
// on the XZ plane scaled by `speed`, or zero when it has arrived (or is waiting for a search). Without a grid it heads straight
// for the target.
namespace detail {
// The walking part shared by the grid and the navmesh: `search(n)` fills r.points and sets n when a search is allowed (canSearch, budget).
template <class SearchFn>
inline Vec3 followWith(Route& r, bool canSearch, SearchFn&& search, Vec3 feet, u32& budget, const FollowParams& p) {
    if (r.repath && budget > 0 && canSearch) {
        --budget;
        r.repath = false;
        u32 n = 0;
        search(n);
        r.count = n;
        r.next = 0;
    }
    Vec3 goal = r.target;
    while (r.next < r.count) {
        const Vec3 w = r.points[r.next];
        const f32 dx = w.x - feet.x, dz = w.z - feet.z;
        if (dx * dx + dz * dz > p.reach * p.reach) {
            goal = w;
            break;
        }
        ++r.next;
        // A path cut short at kRoutePoints: ask for the next search one waypoint early, while the last waypoint is still ahead, so
        // the walker never stands at the end waiting. The search runs from where it is then and replaces the rest of this path.
        // (Without budget it keeps walking to the last waypoint and the check below asks again there.)
        if (r.count == kRoutePoints && r.next + 1 >= r.count) {
            const f32 tx = r.target.x - feet.x, tz = r.target.z - feet.z;
            if (tx * tx + tz * tz > p.stopDistance * p.stopDistance) r.repath = true;
        }
        if (r.next == r.count) goal = feet; // the end: nothing to walk to until the search the lines above asked for has run
    }
    const Vec3 to{goal.x - feet.x, 0.0f, goal.z - feet.z};
    const f32 len2 = mealkit::lengthSq(to);
    const f32 stop = hasPath(r) ? p.waypointStop * p.waypointStop : p.stopDistance * p.stopDistance;
    if (len2 > stop && len2 > 0.0f) return to / std::sqrt(len2) * p.speed;
    return {};
}
} // namespace detail

inline Vec3 follow(Route& r, const mealkit::sim::NavGrid& grid, mealkit::sim::NavSearch& search, Vec3 feet, u32& budget,
                   const FollowParams& p) {
    return detail::followWith(
        r, !grid.empty(),
        [&](u32& n) { mealkit::sim::findPath(grid, search, feet, r.target, r.points.data(), kRoutePoints, n, p.maxExpand); }, feet, budget, p);
}

// The same on a navmesh: the waypoints are the corners of the shortest route (fewer and farther apart than the grid's), so give
// FollowParams::reach a value that suits a mesh. Without a mesh it heads straight for the target.
inline Vec3 follow(Route& r, const mealkit::sim::NavMesh& mesh, mealkit::sim::NavMeshSearch& search, Vec3 feet, u32& budget,
                   const FollowParams& p) {
    return detail::followWith(
        r, !mesh.empty(),
        [&](u32& n) { mealkit::sim::findNavPath(mesh, search, feet, r.target, r.points.data(), kRoutePoints, n, p.maxExpand); }, feet, budget, p);
}

} // namespace ai
