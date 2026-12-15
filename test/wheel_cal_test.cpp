// wheel_cal_test.cpp — the X-drive tracking-wheel calibration's arithmetic
// (src/common/wheel_cal.hpp, 2026-12-14). NO HARDWARE CLAIM: numbers only.

#include "doctest.h"

#include <cmath>

#include "common/wheel_cal.hpp"

using namespace shulib::bench::wheelcal;

TEST_CASE("wheel_cal: body travel follows the heading at the start") {
    const double pi = std::acos(-1.0);
    CHECK(bodyTravel(Axis::Forward, 48.0, 0.0, 0.0) == doctest::Approx(48.0));
    CHECK(bodyTravel(Axis::Lateral, 48.0, 0.0, 0.0) == doctest::Approx(0.0));
    // Facing +Y (90 deg): driving forward moves +Y; strafing left moves -X.
    CHECK(bodyTravel(Axis::Forward, 0.0, 48.0, pi / 2) == doctest::Approx(48.0));
    CHECK(bodyTravel(Axis::Lateral, -24.0, 0.0, pi / 2) == doctest::Approx(24.0));
}

TEST_CASE("wheel_cal: sensors read travel with the right sign") {
    // Driving forward 48 in: the back sensor grows 2 -> 50, the front shrinks 70 -> 22.
    CHECK(sensorTravel(Facing::Back, 2.0, 50.0) == doctest::Approx(48.0));
    CHECK(sensorTravel(Facing::Front, 70.0, 22.0) == doctest::Approx(48.0));
    // Strafing left (+Y): the right sensor grows, the left shrinks.
    CHECK(sensorTravel(Facing::Right, 3.0, 51.0) == doctest::Approx(48.0));
    CHECK(sensorTravel(Facing::Left, 60.0, 12.0) == doctest::Approx(48.0));
    CHECK(axisOf(Facing::Front) == Axis::Forward);
    CHECK(axisOf(Facing::Left) == Axis::Lateral);
}

TEST_CASE("wheel_cal: usable readings") {
    CHECK(usable(30.0, 1.0));
    CHECK_FALSE(usable(393.66, 0.0));  // no object
    CHECK_FALSE(usable(80.0, 1.0));    // past the trusted range
    CHECK_FALSE(usable(30.0, 0.1));    // no confident return
}

TEST_CASE("wheel_cal: the suggested diameter is the pooled ratio") {
    Tally t{};
    CHECK(t.ratio() == doctest::Approx(1.0));
    CHECK(t.add(48.0, 46.73));  // the push test in xdrive_config.hpp: 2.75 x 48 / 46.73
    CHECK(t.suggestedDiameter(2.75) == doctest::Approx(2.75 * 48.0 / 46.73));
    CHECK(t.add(48.0, 47.0));
    CHECK(t.runs == 2);
    CHECK(t.suggestedDiameter(2.75) == doctest::Approx(2.75 * 96.0 / 93.73));
    CHECK(t.spreadPercent() > 0.0);
    // Runs that barely moved, or went the wrong way, are not counted.
    CHECK_FALSE(t.add(2.0, 2.0));
    CHECK_FALSE(t.add(48.0, -48.0));
    CHECK(t.runs == 2);
}
