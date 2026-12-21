// Tests for the X-drive's return-home planner (src/programs/xdrive_home_plan.hpp, 2026-12-21).
// Every plan from many starts must reach home, and every leg of it must stay clear of every element.

#include "doctest.h"

#include "programs/xdrive_home_plan.hpp"

using namespace shulib::bench::xhome;

namespace {
constexpr Pt kHome{-57.0, 0.0};

void checkPlan(Pt start) {
    const Plan p = plan(start, kHome);
    INFO("start " << start.x << ", " << start.y << ": " << p.why);
    REQUIRE(p.ok);
    REQUIRE(p.n >= 1);
    CHECK(p.pts[p.n - 1].x == kHome.x);
    CHECK(p.pts[p.n - 1].y == kHome.y);
    // Every leg after the first is clear; the first is clear unless it is the escape (start blocked).
    for (int i = 1; i < p.n; ++i) {
        CHECK(clearLine(p.pts[i - 1], p.pts[i]));
    }
    if (freeAt(start)) {
        CHECK(clearLine(start, p.pts[0]));
    } else {
        CHECK(freeAt(p.pts[0]));
        CHECK(std::hypot(p.pts[0].x - start.x, p.pts[0].y - start.y) < 24.0);
    }
}
}  // namespace

TEST_CASE("home planner: the home point is free and a clear start goes straight there") {
    CHECK(freeAt(kHome));
    const Plan p = plan({-40.0, 0.0}, kHome);
    REQUIRE(p.ok);
    CHECK(p.n == 1);
}

TEST_CASE("home planner: a start behind the centre goal goes around it") {
    const Plan p = plan({30.0, 0.0}, kHome);
    REQUIRE(p.ok);
    CHECK(p.n >= 2);
    CHECK_FALSE(clearLine({30.0, 0.0}, kHome));
    checkPlan({30.0, 0.0});
}

TEST_CASE("home planner: every start on a 6 in grid reaches home clear of every element") {
    for (double x = -60.0; x <= 60.0; x += 6.0) {
        for (double y = -60.0; y <= 60.0; y += 6.0) {
            checkPlan({x, y});
        }
    }
}

TEST_CASE("home planner: a robot parked against a goal escapes, then plans") {
    checkPlan({-47.091 + 11.0, -23.547});  // touching the black goal on the left wall
    checkPlan({0.0, 10.5});                // touching the centre goal
}

TEST_CASE("home planner: a blocked home point is refused") {
    CHECK_FALSE(plan({-40.0, 0.0}, {0.0, 0.0}).ok);
}
