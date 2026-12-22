#pragma once
// xdrive_tags.hpp — the APRILTAG GOAL TEST (2026-12-21): `make ROBOT=xdrive PROGRAM=tags`, slot 3.
//
// The brain shows what the camera sees; nothing moves until A is pressed and released (3 s countdown).
// Then: goal 0 -> 3 -> 2 -> 0 ... (xdrive_tags_plan.hpp says how) until ANY button or stick, the
// controller dropping, the field disabling, or a problem it names on the screen. A starts it again
// from goal 0. Only the FRONT is guarded while driving in, and the back while backing up: a strafe
// or a turn does not see what is beside the robot.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>

#include "pros/ai_vision.h"
#include "pros/error.h"
#include "pros/misc.h"
#include "pros/screen.h"

#include "common/driver_heading.hpp"
#include "common/screen_text.hpp"
#include "programs/xdrive_auton.hpp"
#include "programs/xdrive_home.hpp"
#include "programs/xdrive_tags_plan.hpp"
#include "shulib/hal/pros/char_sink.hpp"
#include "shulib/math/frame.hpp"
#include "shulib/math/twist2d.hpp"

namespace shulib::bench::xtags {

inline constexpr std::uint8_t kCameraPort = 7;  ///< AIVision1
inline constexpr std::uint8_t kFrontPort = 2;   ///< RobotPortsList.txt (Front distance)

/// The camera: AprilTags (Circle21h7, the family of VEX's field tags) and Game Objects on, colours off.
class Camera {
public:
    /// Writes the set-up and reads it back.
    bool configure() {
        constexpr std::uint8_t kModes = pros::E_AIVISION_MODE_TAGS | pros::E_AIVISION_MODE_OBJECTS;
        constexpr std::uint8_t kMask =
            kModes | pros::E_AIVISION_MODE_COLORS | pros::E_AIVISION_MODE_COLOR_MERGE;
        pros::c::aivision_set_enabled_detection_types(kCameraPort, kModes, kMask);
        pros::c::aivision_set_tag_family_override(kCameraPort, pros::TAG_CIRCLE_21H7);
        const std::int32_t got = pros::c::aivision_get_enabled_detection_types(kCameraPort);
        ok_ = got != PROS_ERR && (got & kMask) == kModes;
        return ok_;
    }
    /// Reads every tag 0..4 in view. A camera that stops answering is set up again (at most 2 / s).
    void read() {
        tags_ = {};
        const std::int32_t n = pros::c::aivision_get_object_count(kCameraPort);
        if (!ok_ || n == PROS_ERR || n < 0) {
            ok_ = false;
            if (++bad_ % 16 == 0) {
                configure();
            }
            return;
        }
        for (std::int32_t i = 0; i < n && i < AIVISION_MAX_OBJECT_COUNT; ++i) {
            const pros::aivision_object_s_t o =
                pros::c::aivision_get_object(kCameraPort, static_cast<std::uint32_t>(i));
            if (o.type != pros::E_AIVISION_DETECTED_TAG || o.id >= tags_.size()) {
                continue;
            }
            const pros::aivision_object_tag_s_t t = o.object.tag;
            const Sight s = fromCorners({t.x0, t.y0, t.x1, t.y1, t.x2, t.y2, t.x3, t.y3});
            Sight& kept = tags_[o.id];
            if (s.seen && (!kept.seen || s.range < kept.range)) {  // two goals with one number: the nearer
                kept = s;
            }
        }
    }
    [[nodiscard]] bool ok() const { return ok_; }
    [[nodiscard]] const std::array<Sight, 5>& tags() const { return tags_; }

private:
    std::array<Sight, 5> tags_{};
    bool ok_ = false;
    int bad_ = 0;
};

/// The run's last 64 lines, repeated while waiting: the drive's own telemetry floods the radio link and
/// most single lines are lost (first run, 2026-12-21).
struct Recap {
    std::array<std::array<char, 176>, 64> lines{};
    std::size_t count = 0;
    std::size_t next = 0;
    void clear() { count = next = 0; }
    char* slot() { return lines[count++ % lines.size()].data(); }
    void repeatOne() {
        const std::size_t n = std::min(count, lines.size());
        if (n > 0) {
            hal::pros::serialLine("RECAP %s", lines[next++ % n].data());
        }
    }
};

/// "0:L12 24in" for every goal tag in view.
inline void describeTags(const Camera& cam, char* out, std::size_t cap) {
    int at = std::snprintf(out, cap, "%s", cam.ok() ? "" : "NO CAMERA ON PORT 7");
    for (const int id : kOrder) {
        const Sight& s = cam.tags()[static_cast<std::size_t>(id)];
        if (cam.ok() && at >= 0 && static_cast<std::size_t>(at) < cap) {
            if (s.seen) {
                at += std::snprintf(out + at, cap - static_cast<std::size_t>(at), "%d:%s%.0f %.0fin  ", id,
                                    s.bearing > 0 ? "L" : "R", std::abs(s.bearing) * 180.0 / kPi, s.range);
            } else {
                at += std::snprintf(out + at, cap - static_cast<std::size_t>(at), "%d:---  ", id);
            }
        }
    }
}

/// The live view until A is released (true), or the robot is disabled (false).
inline bool waitForStart(robot::Robot& r, Camera& cam, const hal::IController& master, hal::IDistance* front,
                         const char* last, Recap& recap) {
    using namespace xauton;
    pros::c::screen_set_eraser(kBg);
    pros::c::screen_erase();
    printText(TextSize::Medium, 8, 8, kText, kBg, "APRILTAG GOALS: 0, 3, 2");
    printText(TextSize::Small, 8, 40, kDim, kBg, "Tag: L or R of the middle (deg), distance (in)");
    printText(TextSize::Small, 8, 130, kWarn, kBg, last, 50);
    printText(TextSize::Small, 8, 200, kDim, kBg, "Press A to start. ANY BUTTON or STICK stops it.");
    int press = 0;  // 0: A must be up first (one already held does not count), 1: up, 2: pressed
    char line[96];
    for (int k = 0; pros::c::competition_is_disabled() == 0; ++k) {
        cam.read();
        const bool ready = driverHeading(r).trusted && front != nullptr && cam.ok();
        if (k % 7 == 0) {
            describeTags(cam, line, sizeof line);
            printText(TextSize::Medium, 8, 62, cam.ok() ? kGood : kBad, kBg, line, 36);
            const double f = xhome::backReading(front);
            std::snprintf(line, sizeof line, "Front sensor: %.1f in", f);
            printText(TextSize::Small, 8, 100, kText, kBg,
                      front == nullptr ? "NO DISTANCE SENSOR ON PORT 2" : (std::isnan(f) ? "Front sensor: ---" : line), 50);
            printText(TextSize::Small, 8, 170, ready ? kGood : kBad, kBg, ready ? "READY" : "NOT READY", 12);
        }
        if (k % 33 == 0) {
            describeTags(cam, line, sizeof line);
            hal::pros::serialLine("TAGS view  %s front %.2f", line, xhome::backReading(front));
        }
        recap.repeatOne();
        const bool a = master.pressed(hal::ControllerButton::A);
        if (press == 2 && !a) {
            if (ready) {
                return true;  // on the RELEASE: a held button would stop the run at once
            }
            press = 1;
        } else if ((press == 0 && !a) || (press == 1 && a)) {
            ++press;
        }
        r.chassis().wait(units::Time{0.03});
    }
    return false;
}

/// The countdown and the run. Returns why it stopped.
inline const char* runTags(robot::Robot& r, xauton::AbortPacer& abort, Camera& cam, hal::IDistance* front,
                           hal::IDistance* back, Recap& recap) {
    using namespace xauton;
    chassis::Chassis& ch = r.chassis();
    hal::IClock& clock = r.context().clock();
    char line[96];
    pros::c::screen_erase();
    printText(TextSize::Large, 8, 20, kWarn, kBg, "STEP BACK");
    printText(TextSize::Small, 8, 200, kDim, kBg, "ANY BUTTON or STICK stops it.");
    abort.arm(/*sticks=*/true);
    for (int k = 0; k < 300 && abort.cause() == nullptr; ++k) {
        ch.wait(units::Time{0.01});
    }
    pros::c::screen_erase();
    printText(TextSize::Small, 8, 200, kDim, kBg, "ANY BUTTON or STICK stops it.");

    Tracker tracker;
    recap.clear();
    const double t0 = clock.now().value();
    const char* why = nullptr;
    Phase shown = Phase::Failed;
    for (int k = 0; why == nullptr; ++k) {
        const math::Pose2d p = ch.pose();
        In in{};
        in.t = clock.now().value();
        in.x = p.x().value();
        in.y = p.y().value();
        in.h = p.heading().radians();
        in.front = xhome::backReading(front);
        in.back = xhome::backReading(back);
        in.polled = k % 3 == 0;
        if (in.polled) {
            cam.read();
            in.tag = cam.tags()[static_cast<std::size_t>(tracker.wanted())];
        }
        const Out o = tracker.step(in);
        if (abort.cause() != nullptr) {
            why = abort.cause();
        } else if (!cam.ok()) {
            why = "the camera stopped answering";
        } else if (!driverHeading(r).trusted) {
            why = "the IMU heading was lost";
        } else if (tracker.phase() == Phase::Failed) {
            why = tracker.why();
        }
        if (why != nullptr) {
            break;
        }
        ch.drive(math::ChassisSpeeds{units::Velocity{o.v}, units::Velocity{o.vy}, units::AngularVelocity{o.w}},
                 math::Frame::Body);
        const bool changed = tracker.phase() != shown;
        if (changed || k % 20 == 0) {
            shown = tracker.phase();
            std::snprintf(line, sizeof line, "TAG %d: %s", tracker.wanted(), phaseWord(shown));
            printText(TextSize::Medium, 8, 20, kGood, kBg, line, 36);
            describeTags(cam, line, sizeof line);
            printText(TextSize::Medium, 8, 62, kText, kBg, line, 36);
        }
        if (changed || k % 100 == 0) {
            std::snprintf(recap.slot(), 176, "%.1fs tag %d %s | %.40s| front %.1f back %.1f | x %.1f y %.1f h %.0f",
                          in.t - t0, tracker.wanted(), phaseWord(shown), line, in.front, in.back, in.x, in.y,
                          p.heading().degrees());
        }
        abort.pace();
    }
    ch.cancel();  // 0 V + brake
    abort.disarm();
    const math::Pose2d end = ch.pose();
    std::snprintf(recap.slot(), 176, "%.1fs STOPPED at tag %d after %d goals: %.50s | x %.1f y %.1f h %.0f",
                  clock.now().value() - t0, tracker.wanted(), tracker.reached(), why, end.x().value(),
                  end.y().value(), end.heading().degrees());
    pros::c::controller_rumble(pros::E_CONTROLLER_MASTER, ".");
    return why;
}

/// opcontrol(): the view and the runs, until the field disables the robot.
inline void run(robot::Robot& r, xauton::AbortPacer& abort, const hal::IController& master, hal::IDistance* front,
                hal::IDistance* back) {
    Camera cam;
    cam.configure();
    char last[64] = "";
    static Recap recap;  // 11 KB: too big for this task's stack
    while (waitForStart(r, cam, master, front, last, recap)) {
        std::snprintf(last, sizeof last, "Stopped: %s", runTags(r, abort, cam, front, back, recap));
    }
    r.chassis().cancel();
}

}  // namespace shulib::bench::xtags
