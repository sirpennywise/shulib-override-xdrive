// drive_tune_math_test.cpp — the X-drive drive tuner's arithmetic (src/common/drive_tune_math.hpp,
// 2026-12-14). NO HARDWARE CLAIM: numbers only.

#include "doctest.h"

#include "common/drive_tune_math.hpp"

using namespace shulib::bench::drivetune;

TEST_CASE("drive_tune: the feedforward fit recovers a clean line") {
    // volts = 0.9 + 0.33 x speed, both directions' points pooled (speeds as magnitudes).
    const double speed[] = {4.85, 9.39, 13.94, 18.48, 4.9, 9.4};
    double volts[6];
    for (int i = 0; i < 6; ++i) {
        volts[i] = 0.9 + 0.33 * speed[i];
    }
    const FfFit f = fitFeedforward(speed, volts, 6);
    CHECK(f.ok);
    CHECK(f.kS == doctest::Approx(0.9));
    CHECK(f.kV == doctest::Approx(0.33));
    CHECK(f.r2 == doctest::Approx(1.0));
    CHECK(speedAt(f, 11.0) == doctest::Approx((11.0 - 0.9) / 0.33));
}

TEST_CASE("drive_tune: too few or stalled points refuse the fit") {
    const double speed[] = {0.0, 0.2, 10.0};
    const double volts[] = {2.0, 3.0, 4.0};
    CHECK_FALSE(fitFeedforward(speed, volts, 3).ok);
}

TEST_CASE("drive_tune: the score prefers fast, clean, settled moves") {
    const MoveResult fast{.settled = true, .seconds = 0.8, .overshoot = 0.0, .finalError = 0.2};
    const MoveResult overshooting{.settled = true, .seconds = 0.7, .overshoot = 6.0, .finalError = 0.2};
    const MoveResult timedOut{.settled = false, .seconds = 3.0, .overshoot = 0.0, .finalError = 4.0};
    CHECK(score(fast, 0.05) < score(overshooting, 0.05));
    CHECK(score(overshooting, 0.05) < score(timedOut, 0.05));
}
