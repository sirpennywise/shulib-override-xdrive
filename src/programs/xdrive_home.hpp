#pragma once
// xdrive_home.hpp — RETURN HOME from driver control (2026-12-21): L1 + R1 together drive the X-drive
// back to the auton start, (-63.387, 0) facing 0 deg, so the driver can work the left wall's toggle.
//
//   1. Turn to face 0 deg (the IMU heading, which drifts ~1 deg a minute).
//   2. Slide (holding 0 deg) along straight legs to (-57, 0), around the goals and loaders
//      (xdrive_home_plan.hpp). Loose pieces and robots are not known: the driver stops it.
//   3. Back up on the BACK distance sensor itself (backToWall), slowing, to ~1 in of the wall; no
//      reading = stop. 2026-12-21: driving the last 6 in on odometry pushed into the wall.
//   4. x re-seated from the sensor (Localizer::seatAxis — x only; y stays the odometry's).
// Any button or stick (past 0.2), the controller dropping, or the field disabling stops it at once.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>

#include "shulib/math/frame.hpp"
#include "shulib/math/twist2d.hpp"

#include "pros/misc.h"

#include "programs/xdrive_auton.hpp"
#include "programs/xdrive_home_plan.hpp"
#include "shulib/chassis/chassis.hpp"
#include "shulib/hal/controller.hpp"
#include "shulib/hal/distance.hpp"
#include "shulib/hal/pros/char_sink.hpp"
#include "shulib/localization/axis.hpp"
#include "shulib/robot/robot.hpp"
#include "shulib/sequence/run_guard.hpp"
#include "shulib/units/literals.hpp"

namespace shulib::bench::xhome {

using namespace units::literals;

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

inline constexpr double kStopGapIn = 1.2;  ///< back sensor reading to stop at (~0.6 in of wall gap at the frame)

/// One back-sensor reading in inches, or NAN when the sensor has no confident return.
inline double backReading(hal::IDistance* dev) {
    if (dev == nullptr) {
        return NAN;
    }
    const double d = dev->distance().value();
    return (dev->confidence() > 0.3 && d > 0.3 && d < 40.0) ? d : NAN;
}

/// The last move: back up on the BACK SENSOR itself (not the odometry), slowing as the wall nears,
/// and stop at kStopGapIn. No reading for 0.15 s stops it: it never backs up blind. Then x is seated
/// from the median reading.
inline void backToWall(robot::Robot& r, sequence::RunGuard& guard, xauton::AbortPacer& abort,
                       hal::IDistance* back, char* line, const char*& result) {
    chassis::Chassis& ch = r.chassis();
    int lost = 0;
    double last = NAN;
    for (int t = 0; t < 500; ++t) {  // 5 s
        if (guard.expired() || abort.cause() != nullptr) {
            ch.cancel();
            return;
        }
        const double d = backReading(back);
        lost = std::isnan(d) ? lost + 1 : 0;
        if (!std::isnan(d)) {
            last = d;
        }
        if (lost > 15) {
            ch.cancel();
            std::snprintf(line, 160, "home: back sensor lost the wall (last %.2f in) -- stopped", last);
            result = line;
            hal::pros::serialLine("%s", line);
            return;
        }
        if (!std::isnan(last) && last <= kStopGapIn) {
            break;
        }
        const math::Pose2d p = ch.pose();
        const double v = std::isnan(last) || lost > 0 ? 0.0 : std::clamp(1.5 * (last - kStopGapIn), 2.0, 10.0);
        const double w = std::clamp(4.0 * p.heading().errorTo(0_deg), -1.0, 1.0);
        const double vy = std::clamp(-1.0 * p.y().value(), -4.0, 4.0);
        ch.drive(math::ChassisSpeeds{units::Velocity{-v}, units::Velocity{vy}, units::AngularVelocity{w}},
                 math::Frame::Body);
        if (t % 10 == 0) {
            hal::pros::serialLine("HOME back %.2f in  odom x %.2f y %.2f h %.1f", last, p.x().value(), p.y().value(),
                        p.heading().degrees());
        }
        guard.pace();
    }
    ch.cancel();
    const double sx = xFromBackSensor(ch, back);
    const double ox = ch.pose().x().value();
    if (std::isnan(sx) || std::abs(sx - ox) > kMaxSeatJumpIn) {
        std::snprintf(line, 160, "home: at the wall; x NOT re-seated (sensor %.2f, odometry %.2f)", sx, ox);
    } else {
        r.localizer().seatAxis(localization::Axis::X, units::Length{sx});
        std::snprintf(line, 160, "home: at the wall; x re-seated %.2f -> %.2f in", ox, sx);
    }
    hal::pros::serialLine("%s", line);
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
    abort.guardWall(back);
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
            hal::pros::serialLine("HOME from (%.1f, %.1f) h %.1f: %d legs, back sensor %.2f in", p.x().value(), p.y().value(),
                        p.heading().degrees(), pl.n, backReading(back));
            Pt at{p.x().value(), p.y().value()};
            for (int i = 0; i < pl.n; ++i) {
                const Pt w = pl.pts[static_cast<std::size_t>(i)];
                const double dist = std::hypot(w.x - at.x, w.y - at.y);
                const bool last = i + 1 == pl.n;
                const control::ExitReason e =
                    ch.strafeTo(units::Length{w.x}, units::Length{w.y},
                                {.timeout = units::Time{1.5 + dist / 15.0},
                                 .maxLinearSpeed = units::Velocity{30.0},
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
            abort.guardWall(nullptr);  // the back-up below stops on the sensor itself
            backToWall(r, guard, abort, back, line, result);
        },
        [] {});
    abort.disarm();
    ch.cancel();
    if (abort.cause() != nullptr) {
        std::snprintf(line, sizeof line, "home: stopped (%s)", abort.cause());
        result = line;
    }
    hal::pros::serialLine("%s", result);
    say(result == line ? hal::LogLevel::Warn : hal::LogLevel::Info, result);
}

}  // namespace shulib::bench::xhome
