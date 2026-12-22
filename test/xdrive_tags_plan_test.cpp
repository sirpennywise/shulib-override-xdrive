// The AprilTag goal test's decisions (src/programs/xdrive_tags_plan.hpp) against a simulated robot:
// lagging drive, a camera 60 ms late with a 74 deg view, round goals, a front distance sensor.

#include "doctest/doctest.h"

#include <cmath>
#include <deque>
#include <vector>

#include "programs/xdrive_tags_plan.hpp"

using namespace shulib::bench::xtags;

namespace {
struct Goal {
    int id;
    double x, y;
};
struct World {
    std::vector<Goal> goals{{0, 0.0, 0.0}, {3, -23.5, -47.1}, {2, -47.1, -23.5}};
    double camRange = 60.0;    // the farthest the camera reads a tag
    double rangeScale = 1.0;   // the camera's range error
    bool frontDead = false;
    // Goals 3 and 2 are SHORT (field run, 2026-12-21): the tag leaves the bottom of the picture about
    // 12 in out, and nearer than 2.8 in the front sensor sees over the goal: nothing, or the wall behind.
    bool shortGoals = true;
    double behind = NAN;
    double x = -64.0, y = 0.0, h = 0.0;
    double minGap = 1e9;       // the closest the frame came to any goal
    std::vector<int> visited;
    std::vector<double> gaps;  // front reading at each arrival
    Tracker t;

    static constexpr double kR = 2.81;

    Sight look(int id) const {
        for (const Goal& g : goals) {
            const double cx = x + kCameraFwdIn * std::cos(h), cy = y + kCameraFwdIn * std::sin(h);
            const double b = wrap(std::atan2(g.y - cy, g.x - cx) - h);
            const double r = std::hypot(g.x - cx, g.y - cy) - kR;
            if (g.id == id && std::abs(b) < 0.6 && r < camRange && r > (shortGoals && id != 0 ? 12.0 : 3.0)) {
                return {true, b, r * rangeScale};
            }
        }
        return {};
    }
    double front() const {
        double best = NAN;
        for (const Goal& g : goals) {
            const double f = (g.x - x) * std::cos(h) + (g.y - y) * std::sin(h);
            const double l = -(g.x - x) * std::sin(h) + (g.y - y) * std::cos(h);
            if (f > 0 && std::abs(l) < kR) {
                const double d = f - std::sqrt(kR * kR - l * l) - kFrontIn;
                if (d < 40.0 && !(best < d)) best = shortGoals && g.id != 0 && d < 2.8 ? behind : d;
            }
        }
        return frontDead ? NAN : best;
    }
    void run(double seconds) {
        std::deque<Sight> late(6);
        double v = 0, vy = 0, w = 0;
        int before = 0;
        for (int k = 0; k * 0.01 < seconds && t.phase() != Phase::Failed; ++k) {
            In in{.t = k * 0.01, .x = x, .y = y, .h = h, .polled = k % 3 == 0, .front = front()};
            late.push_back(look(t.wanted()));
            in.tag = late.front();
            // Near the end of its range the tag comes and goes, and its place jumps by a pixel.
            const double luck = std::fmod(std::abs(std::sin(k * 12.9898) * 43758.5453), 1.0);
            if (in.tag.seen && in.tag.range > 0.8 * camRange * rangeScale && luck < 0.4) in.tag = {};
            in.tag.bearing += (luck - 0.5) * 0.01;
            late.pop_front();
            const int id = t.wanted();
            const Out o = t.step(in);
            if (t.reached() != before) {
                before = t.reached();
                visited.push_back(id);
                double gap = 1e9;
                for (const Goal& g : goals) gap = std::min(gap, std::hypot(g.x - x, g.y - y) - kR - kFrontIn);
                gaps.push_back(gap);
            }
            // Slow commands do not turn the wheels (field run 2: a 1 in/s strafe never moved it).
            const bool stuck = std::abs(o.v) + std::abs(o.vy) + 5.2 * std::abs(o.w) < 1.6;
            v += ((stuck ? 0.0 : o.v) - v) * 0.1;  // ~0.1 s to answer a command
            vy += ((stuck ? 0.0 : o.vy) - vy) * 0.1;
            w += ((stuck ? 0.0 : o.w) - w) * 0.1;
            x += (v * std::cos(h) - vy * std::sin(h)) * 0.01;
            y += (v * std::sin(h) + vy * std::cos(h)) * 0.01;
            h += w * 0.01;
            for (const Goal& g : goals) {
                const double f = (g.x - x) * std::cos(h) + (g.y - y) * std::sin(h);
                const double l = -(g.x - x) * std::sin(h) + (g.y - y) * std::cos(h);
                // the 12 in octagon frame: flats at 6.0, chamfers at 6.96
                const double d = std::max({std::abs(f) - 6.0, std::abs(l) - 6.0,
                                           (std::abs(f) + std::abs(l)) / std::sqrt(2.0) - 6.96});
                minGap = std::min(minGap, d - kR);
            }
        }
    }
};
}  // namespace

TEST_CASE("tags: corners give the side and the distance") {
    // 20 px wide centred at u = 210: RIGHT of the middle, so the bearing is negative.
    const Sight s = fromCorners({200, 130, 220, 130, 220, 111, 200, 111});
    REQUIRE(s.seen);
    CHECK(s.bearing < -0.2);
    CHECK(s.range > 8.0);
    CHECK(s.range < 11.0);
    CHECK(fromCorners({60, 130, 80, 130, 80, 111, 60, 111}).bearing > 0.3);
    CHECK_FALSE(fromCorners({0, 0, 0, 0, 0, 0, 0, 0}).seen);
}

TEST_CASE("tags: 0 -> 3 -> 2 -> 0 -> 3, each stopped 1 in away, nothing touched") {
    for (const double scale : {0.72, 1.0, 1.3}) {      // the camera's range is not calibrated
        for (const double range : {60.0, 25.0, 18.0}) {  // 25 in: measured on the field
            for (const double y0 : {-3.0, 0.0, 3.0}) {
                World wd;
                wd.rangeScale = scale;
                wd.camRange = range;
                wd.y = y0;
                wd.run(180.0);
                CAPTURE(scale);
                CAPTURE(range);
                CAPTURE(y0);
                CAPTURE(wd.t.why());
                REQUIRE(wd.visited.size() >= 5);
                CHECK(wd.visited[0] == 0);
                CHECK(wd.visited[1] == 3);
                CHECK(wd.visited[2] == 2);
                CHECK(wd.visited[3] == 0);
                for (const double g : wd.gaps) {
                    CHECK(g > 0.7);
                    CHECK(g < 1.4);
                }
                CHECK(wd.minGap > 0.5);
            }
        }
    }
}

TEST_CASE("tags: a short goal is finished when the sensor sees the wall over it") {
    for (const bool isShort : {false, true}) {
        World wd;
        wd.shortGoals = isShort;
        wd.behind = 22.0;
        wd.camRange = 25.0;
        wd.run(180.0);
        CAPTURE(isShort);
        CHECK(wd.visited.size() >= 5);
        for (const double g : wd.gaps) {
            CHECK(g > 0.7);
            CHECK(g < 1.4);
        }
        CHECK(wd.minGap > 0.5);
    }
}

TEST_CASE("tags: a first tag too far to read is reached by creeping") {
    World wd;
    wd.camRange = 20.0;
    wd.run(40.0);
    REQUIRE(!wd.visited.empty());
    CHECK(wd.visited[0] == 0);
}

TEST_CASE("tags: goals 2 in off the drawing, and a crooked start, are still found") {
    for (const double off : {-2.0, 2.0}) {
        for (const double h0 : {-0.08, 0.0, 0.08}) {
            World wd;
            wd.camRange = 25.0;
            wd.h = h0;
            wd.goals = {{0, 0.0, 0.0}, {3, -23.5 + off, -47.1 - off}, {2, -47.1 - off, -23.5 + off}};
            wd.run(180.0);
            CAPTURE(off);
            CAPTURE(h0);
            CAPTURE(wd.t.why());
            CHECK(wd.visited.size() >= 5);
            CHECK(wd.minGap > 0.5);
        }
    }
}

TEST_CASE("tags: a missing tag stops it after one full turn") {
    World wd;
    wd.goals.erase(wd.goals.begin() + 1);
    wd.run(60.0);
    CHECK(wd.visited.size() == 1);
    CHECK(wd.t.phase() == Phase::Failed);
    CHECK(wd.minGap > 0.5);
}

TEST_CASE("tags: a dead front sensor stops it before the goal") {
    World wd;
    wd.frontDead = true;
    wd.run(60.0);
    CHECK(wd.visited.empty());
    CHECK(wd.t.phase() == Phase::Failed);
    CHECK(wd.minGap > 1.0);
}
