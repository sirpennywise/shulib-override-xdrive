#pragma once
// xdrive_home.hpp — RETURN HOME from driver control (2026-12-21): L1 + R1 together drive the X-drive
// back to the auton start, (-63.387, 0) facing 0 deg, so the driver can work the left wall's toggle.
//
//   1. Turn to face 0 deg (the IMU heading, which drifts ~1 deg a minute).
//   2. Slide (holding 0 deg) along straight legs to (-57, 0), around the goals and loaders
//      (xdrive_home_plan.hpp). Loose pieces and robots are not known: the driver stops it.
//   3. Stopped there, the BACK distance sensor reads the left wall ~7 in away: x is re-seated from it
//      (Localizer::seatAxis — x only; y stays the odometry's, the right sensor's wall is 64 in off).
//   4. Slide back to (-63.387, 0) on the corrected x.
// Any button or stick (past 0.2), the controller dropping, or the field disabling stops it at once.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>

#include "pros/misc.h"

#include "programs/xdrive_auton.hpp"
#include "programs/xdrive_home_plan.hpp"
#include "shulib/chassis/chassis.hpp"
#include "shulib/hal/controller.hpp"
#include "shulib/hal/distance.hpp"
#include "shulib/localization/axis.hpp"
#include "shulib/robot/robot.hpp"
#include "shulib/sequence/run_guard.hpp"
#include "shulib/units/literals.hpp"

namespace shulib::bench::xhome {

using namespace units::literals;

inline constexpr Pt kHomePoint{-63.387, 0.0};  ///< the auton start (route maker), back ~0.8 in off the wall
inline constexpr Pt kReadPoint{-57.0, 0.0};    ///< where the back sensor reads the wall (~7.3 in: its ±0.6 in range)
inline constexpr double kBackLensIn = 5.94;    ///< back sensor lens behind the centre (frame: 152.4 - 1.5 mm)
inline constexpr double kMaxSeatJumpIn = 12.0; ///< a reading this far from the odometry is something else: refused
inline constexpr std::uint8_t kBackPort = 4;   ///< RobotPortsList.txt (Back distance)

/// The back sensor's x for the robot, from the median of a few readings; NAN when too few were good.
inline double xFromBackSensor(chassis::Chassis& ch, hal::IDistance* dev) {
    if (dev == nullptr) {
        return NAN;
    }
    std::array<double, 12> got{};
    int n = 0;
    ch.wait(0.25_s);  // let it come to rest
    for (int i = 0; i < 12; ++i) {
        const double d = dev->distance().value();
        if (dev->confidence() > 0.5 && d > 0.5 && d < 30.0) {
            got[static_cast<std::size_t>(n++)] = d;
        }
        ch.wait(0.035_s);  // the sensor's ~33 ms update
    }
    if (n < 6) {
        return NAN;
    }
    std::sort(got.begin(), got.begin() + n);
    const double d = got[static_cast<std::size_t>(n / 2)];
    const double h = ch.pose().heading().radians();
    return -kWall + (d + kBackLensIn) * std::cos(h);
}

/// Run the macro. The caller has stopped driver control (no motion active).
inline void run(robot::Robot& r, sequence::RunGuard& guard, xauton::AbortPacer& abort,
                const hal::IController& master, hal::IDistance* back, hal::ITelemetrySink& log) {
    chassis::Chassis& ch = r.chassis();
    char line[160];
    const auto say = [&](hal::LogLevel lvl, const char* text) {
        log.log(lvl, "HOME", text);
        pros::c::controller_rumble(pros::E_CONTROLLER_MASTER, ".");  // one buzz: finished or stopped
    };
    // The buttons that started it are still down: wait (up to 2 s) for every button to be released,
    // or the abort below would fire on the first tick.
    for (int t = 0; t < 200; ++t) {
        bool down = false;
        for (int b = 0; b <= static_cast<int>(hal::ControllerButton::A); ++b) {
            down = down || master.pressed(static_cast<hal::ControllerButton>(b));
        }
        if (!down) {
            break;
        }
        ch.wait(0.01_s);
    }

    const char* result = "home: done";
    abort.arm(/*sticks=*/true);
    sequence::RunGuardConfig cfg{};
    cfg.endActionAt = 20.0_s;
    cfg.hardStopAt = 20.5_s;
    guard.run(
        ch, cfg,
        [&] {
            if (ch.turnTo(0_deg, {.timeout = 2.0_s}) == control::ExitReason::Cancelled || guard.expired()) {
                return;
            }
            const math::Pose2d p = ch.pose();
            const Plan pl = plan({p.x().value(), p.y().value()}, kReadPoint);
            if (!pl.ok) {
                std::snprintf(line, sizeof line, "home: no path from (%.1f, %.1f): %s", p.x().value(),
                              p.y().value(), pl.why);
                result = line;
                return;
            }
            Pt at{p.x().value(), p.y().value()};
            for (int i = 0; i < pl.n; ++i) {
                const Pt w = pl.pts[static_cast<std::size_t>(i)];
                const double dist = std::hypot(w.x - at.x, w.y - at.y);
                const bool last = i + 1 == pl.n;
                const control::ExitReason e =
                    ch.strafeTo(units::Length{w.x}, units::Length{w.y},
                                {.timeout = units::Time{1.5 + dist / 20.0},
                                 .positionTolerance = units::Length{last ? 1.0 : 2.5}});
                if (guard.expired()) {
                    return;
                }
                if (e == control::ExitReason::TimedOut && !last) {
                    // Blocked (a robot, a pile of pieces): stop rather than push.
                    std::snprintf(line, sizeof line, "home: leg %d of %d timed out at (%.1f, %.1f) -- stopped", i + 1,
                                  pl.n, ch.pose().x().value(), ch.pose().y().value());
                    result = line;
                    return;
                }
                at = w;
            }
            const double sx = xFromBackSensor(ch, back);
            const double ox = ch.pose().x().value();
            if (std::isnan(sx)) {
                std::snprintf(line, sizeof line, "home: back sensor had no steady reading -- x kept at %.2f", ox);
                log.log(hal::LogLevel::Warn, "HOME", line);
            } else if (std::abs(sx - ox) > kMaxSeatJumpIn) {
                std::snprintf(line, sizeof line, "home: back sensor says x %.2f, odometry %.2f -- too far apart, kept",
                              sx, ox);
                log.log(hal::LogLevel::Warn, "HOME", line);
            } else {
                r.localizer().seatAxis(localization::Axis::X, units::Length{sx});
                std::snprintf(line, sizeof line, "home: x re-seated from the back sensor: %.2f -> %.2f in", ox, sx);
                log.log(hal::LogLevel::Info, "HOME", line);
            }
            ch.strafeTo(units::Length{kHomePoint.x}, units::Length{kHomePoint.y},
                        {.timeout = 2.5_s, .positionTolerance = 0.75_in});
        },
        [] {});
    abort.disarm();
    ch.cancel();
    if (abort.cause() != nullptr) {
        std::snprintf(line, sizeof line, "home: stopped (%s)", abort.cause());
        result = line;
    }
    say(result == line ? hal::LogLevel::Warn : hal::LogLevel::Info, result);
}

}  // namespace shulib::bench::xhome
