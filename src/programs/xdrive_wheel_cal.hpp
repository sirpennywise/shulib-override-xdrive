#pragma once
//
// xdrive_wheel_cal.hpp — TRACKING-WHEEL CALIBRATION for the X-drive (2026-12-14).
//
// Press the DOWN arrow in the X-drive program (driver control) to open it (X until 2026-12-14). The robot drives 48 in on its own,
// using a distance sensor pointed at a field wall as the TRUE distance, and compares that with what
// the odometry (the tracking wheels) says it travelled. After a few runs the screen shows the wheel
// diameter to type into src/robots/xdrive_config.hpp.
//
//   UP    drive FORWARD 48 in   (forward/vertical wheel)  - back sensor (16) or front sensor (18)
//   DOWN  drive BACKWARD 48 in  (forward/vertical wheel)
//   LEFT  strafe LEFT 48 in     (sideways/horizontal wheel) - right sensor (17) or left sensor (19)
//   RIGHT strafe RIGHT 48 in    (sideways/horizontal wheel)
//   Y     clear the results     B  STOP a run / leave calibration (back to driving)
//
// A sensor counts for a run only when it sees a wall (closer than 75 in, with a confident return)
// at BOTH the start and the end. When both sensors on an axis see a wall, their average is used.
// Every run is also written to serial ("CAL" lines).
//
// The arithmetic is src/common/wheel_cal.hpp (host-tested). Everything here is PROS: the robot must
// be enabled (driver control) and the field disabling it stops a run at once.

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "pros/misc.h"
#include "pros/screen.h"

#include "common/screen_text.hpp"
#include "common/wheel_cal.hpp"
#include "shulib/calibration/calibrate_panel.hpp"
#include "shulib/hal/controller.hpp"
#include "shulib/hal/distance.hpp"
#include "shulib/hal/pros/device_provider.hpp"
#include "shulib/hal/telemetry_sink.hpp"
#include "shulib/localization/wall_reset.hpp"
#include "shulib/math/frame.hpp"
#include "shulib/math/twist2d.hpp"
#include "shulib/robot/robot.hpp"
#include "shulib/units/quantity.hpp"

namespace shulib::bench::wheelcal {

// ═══ THE NUMBERS ════════════════════════════════════════════════════════════════════
inline constexpr std::uint8_t kFrontDistancePort = 18;  // RobotPortsList.txt
inline constexpr std::uint8_t kBackDistancePort = 16;   // RobotPortsList.txt
inline constexpr double kRunIn = 48.0;          ///< how far one run goes, inches
inline constexpr double kMaxSpeed = 14.0;       ///< in/s — slow, so the wheels do not slip
inline constexpr double kMinSpeed = 3.0;        ///< in/s — the creep at the end of a run
inline constexpr double kAccel = 16.0;          ///< in/s^2 — the gentle start
inline constexpr double kSlowGain = 1.0;        ///< 1/s — speed = gain x inches left
inline constexpr double kHeadingGain = 3.0;     ///< (rad/s) per rad of heading error
inline constexpr double kMaxOmega = 1.0;        ///< rad/s
inline constexpr double kTimeoutS = 12.0;       ///< a run longer than this is stopped
inline constexpr double kOverrunIn = 15.0;      ///< odometry this far past 48 in => the sensor lost the wall
inline constexpr int kSampleTicks = 30;         ///< 300 ms of readings averaged at each end
inline constexpr int kSettleTicks = 50;         ///< 500 ms still before the end readings

// ═══ THE SCREEN ═══════════════════════════════════════════════════════════════════════
inline constexpr std::uint32_t kBg = 0x101418, kText = 0xF0F0F0, kDim = 0x9AA4AE, kWarn = 0xE8B23A,
                               kGood = 0x5BC46A, kBad = 0xE2564A;
inline constexpr std::int16_t kX = 8;

struct Sensor {
    Facing facing;
    hal::IDistance* dev;  ///< nullptr when the provider would not make it
    const char* name;
};

struct Ends {
    double in[4] = {0, 0, 0, 0};
    bool ok[4] = {false, false, false, false};
};

class Calibrator {
public:
    Calibrator(robot::Robot& r, hal::pros::ProsDeviceProvider& devices, hal::IController& master)
        : r_{r}, devices_{devices}, master_{master} {
        sensors_[0] = {Facing::Front, devices.distance(kFrontDistancePort), "F"};
        sensors_[1] = {Facing::Back, devices.distance(kBackDistancePort), "B"};
        sensors_[2] = {Facing::Left, r.wallSensor(localization::WallSide::Left), "L"};
        sensors_[3] = {Facing::Right, r.wallSensor(localization::WallSide::Right), "R"};
    }

    /// The calibration screen, until B (or the field disables the robot). Commands the drive only
    /// during a run; between runs the drive is stopped (brake).
    void run() {
        r_.chassis().cancel();
        paintAll();
        hal::ButtonEdge up{}, down{}, left{}, right{}, clear{}, exitBtn{};
        // A button already held when the screen opens is not a press (the X that opened it).
        (void)up.update(true), (void)down.update(true), (void)left.update(true), (void)right.update(true);
        (void)clear.update(true), (void)exitBtn.update(true);
        int tick = 0;
        while (true) {
            if (pros::c::competition_is_disabled() != 0) {
                r_.chassis().cancel();
                return;
            }
            r_.localizer().update();
            if (exitBtn.update(master_.pressed(hal::ControllerButton::B))) {
                return;
            }
            if (clear.update(master_.pressed(hal::ControllerButton::Y))) {
                fwd_ = Tally{};
                lat_ = Tally{};
                setStatus("Results cleared.", kDim);
                paintResults();
            }
            if (up.update(master_.pressed(hal::ControllerButton::Up))) {
                doRun(Axis::Forward, +1.0, "FORWARD");
            } else if (down.update(master_.pressed(hal::ControllerButton::Down))) {
                doRun(Axis::Forward, -1.0, "BACKWARD");
            } else if (left.update(master_.pressed(hal::ControllerButton::Left))) {
                doRun(Axis::Lateral, +1.0, "LEFT");
            } else if (right.update(master_.pressed(hal::ControllerButton::Right))) {
                doRun(Axis::Lateral, -1.0, "RIGHT");
            }
            if (++tick % 20 == 0) {
                paintWalls();
            }
            devices_.pacer().pace();
        }
    }

private:
    // ── readings ────────────────────────────────────────────────────────────────────
    bool readOne(int i, double& out) const {
        const Sensor& s = sensors_[i];
        if (s.dev == nullptr) {
            return false;
        }
        const double d = s.dev->distance().value();
        if (!usable(d, s.dev->confidence())) {
            return false;
        }
        out = d;
        return true;
    }

    /// kSampleTicks ticks of readings, averaged per sensor (a sensor is OK when at least half its
    /// readings were usable). The localizer keeps updating.
    Ends sample() {
        double sum[4] = {0, 0, 0, 0};
        int n[4] = {0, 0, 0, 0};
        for (int t = 0; t < kSampleTicks; ++t) {
            r_.localizer().update();
            for (int i = 0; i < 4; ++i) {
                double d = 0.0;
                if (readOne(i, d)) {
                    sum[i] += d;
                    ++n[i];
                }
            }
            devices_.pacer().pace();
        }
        Ends e{};
        for (int i = 0; i < 4; ++i) {
            e.ok[i] = n[i] >= kSampleTicks / 2;
            e.in[i] = e.ok[i] ? sum[i] / n[i] : 0.0;
        }
        return e;
    }

    double odomTravel(const math::Pose2d& start, double dir, Axis axis) const {
        const math::Pose2d p = r_.chassis().pose();
        return dir * bodyTravel(axis, p.x().value() - start.x().value(), p.y().value() - start.y().value(),
                                start.heading().radians());
    }

    // ── one run ─────────────────────────────────────────────────────────────────────
    void doRun(Axis axis, double dir, const char* word) {
        hal::ITelemetrySink& log = devices_.telemetry();
        char line[200];
        setStatus("Reading the walls...", kDim);
        const Ends start = sample();
        bool any = false;
        for (int i = 0; i < 4; ++i) {
            any = any || (axisOf(sensors_[i].facing) == axis && start.ok[i]);
        }
        if (!any) {
            setStatus(axis == Axis::Forward ? "No wall: F or B sensor must see one < 75 in"
                                            : "No wall: L or R sensor must see one < 75 in",
                      kBad);
            return;
        }
        const math::Pose2d startPose = r_.chassis().pose();
        const math::Angle startHeading = startPose.heading();
        const double t0 = devices_.clock().now().value();
        const char* abort = nullptr;
        int tick = 0;
        while (true) {
            if (pros::c::competition_is_disabled() != 0) {
                abort = "robot disabled";
                break;
            }
            if (master_.pressed(hal::ControllerButton::B)) {
                abort = "stopped with B";
                break;
            }
            const double t = devices_.clock().now().value() - t0;
            if (t > kTimeoutS) {
                abort = "took too long";
                break;
            }
            // Progress: the sensors that saw a wall at the start and still see one; else odometry.
            const double odom = odomTravel(startPose, dir, axis);
            double sum = 0.0;
            int n = 0;
            for (int i = 0; i < 4; ++i) {
                double d = 0.0;
                if (axisOf(sensors_[i].facing) == axis && start.ok[i] && readOne(i, d)) {
                    sum += dir * sensorTravel(sensors_[i].facing, start.in[i], d);
                    ++n;
                }
            }
            const double progress = n > 0 ? sum / n : odom;
            if (progress >= kRunIn) {
                break;
            }
            if (odom > kRunIn + kOverrunIn) {
                abort = "sensor lost the wall";
                break;
            }
            double v = kSlowGain * (kRunIn - progress);
            v = v < kMinSpeed ? kMinSpeed : v;
            v = v > kMaxSpeed ? kMaxSpeed : v;
            v = v > kAccel * t + kMinSpeed ? kAccel * t + kMinSpeed : v;
            double w = kHeadingGain * r_.chassis().pose().heading().errorTo(startHeading);
            w = w > kMaxOmega ? kMaxOmega : (w < -kMaxOmega ? -kMaxOmega : w);
            const double vx = axis == Axis::Forward ? dir * v : 0.0;
            const double vy = axis == Axis::Lateral ? dir * v : 0.0;
            r_.chassis().drive(math::ChassisSpeeds{units::Velocity{vx}, units::Velocity{vy},
                                                   units::AngularVelocity{w}},
                               math::Frame::Body);
            if (++tick % 10 == 1) {
                char s[64];
                std::snprintf(s, sizeof s, "Driving %s ... %5.1f / %.0f in", word, progress, kRunIn);
                setStatus(s, kWarn);
            }
            devices_.pacer().pace();
        }
        r_.chassis().cancel();  // 0 V + brake
        if (abort != nullptr) {
            std::snprintf(line, sizeof line, "Run %s STOPPED: %s (not counted)", word, abort);
            setStatus(line, kBad);
            log.log(hal::LogLevel::Warn, "CAL", line);
            return;
        }
        setStatus("Stopped. Settling, reading the walls...", kDim);
        for (int t = 0; t < kSettleTicks; ++t) {
            r_.localizer().update();
            devices_.pacer().pace();
        }
        const Ends end = sample();
        const double odom = odomTravel(startPose, dir, axis);
        const double turnDeg = startHeading.errorTo(r_.chassis().pose().heading()) * 180.0 / 3.14159265358979;
        double sum = 0.0;
        int n = 0;
        char perSensor[64] = "";
        for (int i = 0; i < 4; ++i) {
            if (axisOf(sensors_[i].facing) == axis && start.ok[i] && end.ok[i]) {
                const double tr = dir * sensorTravel(sensors_[i].facing, start.in[i], end.in[i]);
                sum += tr;
                ++n;
                char one[24];
                std::snprintf(one, sizeof one, " %s%.2f", sensors_[i].name, tr);
                std::strncat(perSensor, one, sizeof perSensor - std::strlen(perSensor) - 1);
            }
        }
        if (n == 0) {
            setStatus("Lost the wall at the end (too far?) - not counted", kBad);
            log.log(hal::LogLevel::Warn, "CAL", "run not counted: no sensor saw a wall at both ends");
            return;
        }
        const double truth = sum / n;
        Tally& tally = axis == Axis::Forward ? fwd_ : lat_;
        const bool counted = tally.add(truth, odom);
        std::snprintf(last_, sizeof last_, "Last: true%s odom %.2f turn %.1f", perSensor, odom, turnDeg);
        std::snprintf(line, sizeof line,
                      "%s run %s: true %.3f in (sensors%s) odom %.3f in ratio %.5f turn %.2f deg -> "
                      "%s wheel: %d runs, diameter %.4f in",
                      axis == Axis::Forward ? "FORWARD-wheel" : "SIDEWAYS-wheel", word, truth, perSensor, odom,
                      odom != 0.0 ? truth / odom : 0.0, turnDeg, counted ? "counted" : "NOT counted",
                      tally.runs, tally.suggestedDiameter(configuredDiameter(axis)));
        log.log(hal::LogLevel::Info, "CAL", line);
        paintResults();
        setStatus(counted ? "Done. Run the other way to come back." : "Too short - not counted", counted ? kGood : kBad);
    }

    double configuredDiameter(Axis axis) const {
        const auto& w = r_.config().odometry.wheels;
        return (axis == Axis::Forward ? w.forward.wheelDiameter : w.lateral.wheelDiameter).value();
    }

    // ── painting ────────────────────────────────────────────────────────────────────
    void setStatus(const char* s, std::uint32_t pen) { printText(TextSize::Small, kX, 200, pen, kBg, s, 50); }

    void paintWalls() {
        char buf[96];
        char part[4][14];
        for (int i = 0; i < 4; ++i) {
            double d = 0.0;
            if (sensors_[i].dev == nullptr) {
                std::snprintf(part[i], sizeof part[i], "%s none", sensors_[i].name);
            } else if (readOne(i, d)) {
                std::snprintf(part[i], sizeof part[i], "%s %5.1f", sensors_[i].name, d);
            } else {
                std::snprintf(part[i], sizeof part[i], "%s   -- ", sensors_[i].name);
            }
        }
        std::snprintf(buf, sizeof buf, "Walls (in): %s  %s  %s  %s", part[0], part[1], part[2], part[3]);
        printText(TextSize::Small, kX, 64, kText, kBg, buf, 50);
    }

    void paintTally(const Tally& t, Axis axis, std::int16_t y, const char* title) {
        char buf[64];
        std::snprintf(buf, sizeof buf, "%s  runs: %d", title, t.runs);
        printText(TextSize::Small, kX, y, kWarn, kBg, buf, 50);
        const double now = configuredDiameter(axis);
        if (t.runs == 0) {
            std::snprintf(buf, sizeof buf, "  now %.3f in -> (no runs yet)", now);
        } else {
            std::snprintf(buf, sizeof buf, "  now %.3f in -> USE %.4f in  (+-%.1f pct)", now,
                          t.suggestedDiameter(now), t.spreadPercent());
        }
        printText(TextSize::Small, kX, static_cast<std::int16_t>(y + 16), t.runs > 0 ? kGood : kDim, kBg, buf, 50);
    }

    void paintResults() {
        paintTally(fwd_, Axis::Forward, 88, "FORWARD wheel (vertical, UP/DOWN)");
        paintTally(lat_, Axis::Lateral, 128, "SIDEWAYS wheel (horizontal, LEFT/RIGHT)");
        printText(TextSize::Small, kX, 172, kDim, kBg, last_, 50);
    }

    void paintAll() {
        pros::c::screen_set_eraser(kBg);
        pros::c::screen_erase();
        printText(TextSize::Medium, kX, 4, kText, kBg, "TRACKING WHEEL CALIBRATION");
        printText(TextSize::Small, kX, 30, kDim, kBg, "UP/DOWN: drive 48 in   LEFT/RIGHT: strafe 48 in");
        printText(TextSize::Small, kX, 46, kDim, kBg, "Y: clear results    B: STOP / back to driving");
        paintWalls();
        paintResults();
        setStatus("Ready. Start a few inches from a wall.", kDim);
        printText(TextSize::Small, kX, 218, kDim, kBg, "Do 2+ runs each way; pct = spread between runs.");
    }

    robot::Robot& r_;
    hal::pros::ProsDeviceProvider& devices_;
    hal::IController& master_;
    Sensor sensors_[4]{};
    Tally fwd_{};
    Tally lat_{};
    char last_[128] = "Last run: -";
};

}  // namespace shulib::bench::wheelcal
