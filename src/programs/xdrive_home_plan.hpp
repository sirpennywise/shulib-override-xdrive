#pragma once
// xdrive_home_plan.hpp — the RETURN-HOME path planner (2026-12-21): straight legs from where the robot
// is to a goal point that keep the robot clear of the field's fixed elements (the 9 goals, the 4
// loaders). Pure: no PROS, no shulib, so the host test (test/xdrive_home_plan_test.cpp) builds it with
// any g++. Field inches, the route maker's frame (+x toward the right wall, +y toward the blue wall).
//
// How: a 2 in grid over the field; a cell is blocked when the robot's centre there would bring the
// robot within kMargin of an element (each element a circle, the robot a circle of its corner
// radius) or of a wall. A* (8 neighbours) finds the cells; the path is then shortened by skipping any
// waypoint the straight line can skip without entering a blocked circle. Loose game pieces and other
// robots are NOT here: the robot cannot see them (the driver's stick or any button stops the macro).

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <queue>
#include <vector>

namespace shulib::bench::xhome {

struct Pt {
    double x;
    double y;
};
struct Zone {
    double x;
    double y;
    double r;  ///< the element's own radius, inches (before the robot is added)
};

inline constexpr double kWall = 70.205;        ///< wall inner face, |x| and |y| (route maker field)
inline constexpr double kRobotRadius = 7.12;   ///< centre to the octagon's outermost corner (12 in frame)
inline constexpr double kMargin = 2.0;         ///< extra clearance kept from every element
inline constexpr double kWallClear = kRobotRadius + 0.5;  ///< centre kept this far from a wall
inline constexpr double kGoalR = 2.81 + 1.06;  ///< goal base radius + the coloured goals' overhang
inline constexpr double kLoaderR = 2.75;       ///< 4.0 x 3.7 in loader, as its half diagonal

/// The fixed field elements (route maker site data, src: field.obstacles, 2026-12-21).
inline constexpr std::array<Zone, 13> kZones{{
    {0.0, 0.0, kGoalR},
    {47.091, -23.547, kGoalR}, {23.547, -47.091, kGoalR}, {-47.091, 23.547, kGoalR},
    {-23.547, 47.091, kGoalR}, {-47.091, -23.547, kGoalR}, {-23.547, -47.091, kGoalR},
    {23.547, 47.091, kGoalR}, {47.091, 23.547, kGoalR},
    {-58.764, -68.34, kLoaderR}, {58.764, -68.34, kLoaderR},
    {-58.764, 68.34, kLoaderR}, {58.764, 68.34, kLoaderR},
}};

/// True when a robot centred at p touches no element or wall (with the margin).
inline bool freeAt(Pt p) {
    const double lim = kWall - kWallClear;
    if (std::abs(p.x) > lim || std::abs(p.y) > lim) {
        return false;
    }
    for (const Zone& z : kZones) {
        const double keep = z.r + kRobotRadius + kMargin;
        if (std::hypot(p.x - z.x, p.y - z.y) < keep) {
            return false;
        }
    }
    return true;
}

/// True when the robot can slide straight from a to b: every element's circle stays clear of the
/// segment, and both ends are inside the walls' limit (the field is convex, so the segment is too).
inline bool clearLine(Pt a, Pt b) {
    const double lim = kWall - kWallClear;
    for (const Pt& p : {a, b}) {
        if (std::abs(p.x) > lim || std::abs(p.y) > lim) {
            return false;
        }
    }
    const double dx = b.x - a.x, dy = b.y - a.y, len2 = dx * dx + dy * dy;
    for (const Zone& z : kZones) {
        double t = len2 > 0.0 ? ((z.x - a.x) * dx + (z.y - a.y) * dy) / len2 : 0.0;
        t = std::clamp(t, 0.0, 1.0);
        const double keep = z.r + kRobotRadius + kMargin;
        if (std::hypot(a.x + t * dx - z.x, a.y + t * dy - z.y) < keep) {
            return false;
        }
    }
    return true;
}

inline constexpr int kMaxWaypoints = 12;
struct Plan {
    bool ok = false;
    int n = 0;                              ///< waypoints in order, the last is the goal
    std::array<Pt, kMaxWaypoints> pts{};
    const char* why = "";
};

/// Plan from `start` to `goal`. The goal must be free. A start inside a blocked circle (the robot
/// parked against a goal) first escapes to the nearest free grid cell, by a straight move AWAY.
inline Plan plan(Pt start, Pt goal) {
    Plan out{};
    if (!freeAt(goal)) {
        out.why = "the home point is blocked";
        return out;
    }
    if (clearLine(start, goal)) {
        out.ok = true;
        out.n = 1;
        out.pts[0] = goal;
        return out;
    }
    constexpr double kCell = 2.0;
    constexpr int kN = static_cast<int>(2 * 70 / kCell) + 1;  // 71 cells a side, centres -70 .. 70
    const auto cx = [](int i) { return -70.0 + i * kCell; };
    const auto idx = [](double v) { return std::clamp(static_cast<int>(std::lround((v + 70.0) / kCell)), 0, kN - 1); };
    std::vector<unsigned char> blocked(kN * kN);
    for (int j = 0; j < kN; ++j) {
        for (int i = 0; i < kN; ++i) {
            blocked[j * kN + i] = freeAt({cx(i), cx(j)}) ? 0 : 1;
        }
    }
    // The start cell: the nearest free cell to `start` (itself when free).
    int si = idx(start.x), sj = idx(start.y);
    Pt escape{};
    bool escaped = false;
    if (blocked[sj * kN + si] || !clearLine(start, {cx(si), cx(sj)})) {
        double best = 1e9;
        for (int j = 0; j < kN; ++j) {
            for (int i = 0; i < kN; ++i) {
                const double d = std::hypot(cx(i) - start.x, cx(j) - start.y);
                if (!blocked[j * kN + i] && d < best) {
                    best = d;
                    si = i;
                    sj = j;
                }
            }
        }
        if (best > 24.0) {
            out.why = "the robot is not near any open space";
            return out;
        }
        escape = {cx(si), cx(sj)};
        escaped = true;
    }
    const int gi = idx(goal.x), gj = idx(goal.y);
    if (blocked[gj * kN + gi]) {
        out.why = "the home point's grid cell is blocked";
        return out;
    }
    // A* over the free cells, 8 neighbours; a diagonal step may not cut a blocked corner.
    std::vector<double> g(kN * kN, 1e18);
    std::vector<int> from(kN * kN, -1);
    using Item = std::pair<double, int>;
    std::priority_queue<Item, std::vector<Item>, std::greater<Item>> open;
    const int s = sj * kN + si, t = gj * kN + gi;
    const auto h = [&](int c) { return std::hypot(cx(c % kN) - cx(gi), cx(c / kN) - cx(gj)); };
    g[s] = 0.0;
    open.push({h(s), s});
    while (!open.empty()) {
        const auto [f, c] = open.top();
        open.pop();
        if (c == t) {
            break;
        }
        if (f - h(c) > g[c] + 1e-9) {
            continue;  // stale entry
        }
        const int ci = c % kN, cj = c / kN;
        for (int dj = -1; dj <= 1; ++dj) {
            for (int di = -1; di <= 1; ++di) {
                const int ni = ci + di, nj = cj + dj;
                if ((di == 0 && dj == 0) || ni < 0 || nj < 0 || ni >= kN || nj >= kN) {
                    continue;
                }
                const int nc = nj * kN + ni;
                if (blocked[nc] || (di != 0 && dj != 0 && (blocked[cj * kN + ni] || blocked[nj * kN + ci]))) {
                    continue;
                }
                const double ng = g[c] + kCell * ((di != 0 && dj != 0) ? 1.41421356 : 1.0);
                if (ng < g[nc]) {
                    g[nc] = ng;
                    from[nc] = c;
                    open.push({ng + h(nc), nc});
                }
            }
        }
    }
    if (from[t] < 0 && t != s) {
        out.why = "no open path to the home point";
        return out;
    }
    // The cell path, start -> goal, with the exact goal in place of its cell centre.
    std::vector<Pt> cells;
    for (int c = t; c != -1; c = (c == s ? -1 : from[c])) {
        cells.push_back({cx(c % kN), cx(c / kN)});
    }
    std::reverse(cells.begin(), cells.end());
    cells.back() = goal;
    // Shorten: from each kept point, jump to the farthest later point the straight line reaches.
    std::vector<Pt> kept;
    Pt at = escaped ? escape : start;
    if (escaped) {
        kept.push_back(escape);
    }
    std::size_t k = 0;
    if (cells.size() == 1) {
        kept.push_back(goal);  // the start and goal share a cell
    }
    while (k + 1 < cells.size()) {
        std::size_t far = k + 1;
        for (std::size_t m = cells.size() - 1; m > k; --m) {
            if (clearLine(at, cells[m])) {
                far = m;
                break;
            }
        }
        at = cells[far];
        kept.push_back(at);
        k = far;
        if (k + 1 >= cells.size()) {
            break;
        }
    }
    if (kept.empty() || kept.size() > static_cast<std::size_t>(kMaxWaypoints)) {
        out.why = kept.empty() ? "empty path" : "the path has too many turns";
        return out;
    }
    out.ok = true;
    out.n = static_cast<int>(kept.size());
    std::copy(kept.begin(), kept.end(), out.pts.begin());
    return out;
}

}  // namespace shulib::bench::xhome
