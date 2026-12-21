#pragma once
//
// xdrive_tune.hpp — the X-drive's DRIVE TUNER: it measures the numbers motion control needs
// (2026-12-14). Open it with the UP arrow in the X-drive program's driver control.
//
//   UP/DOWN pick a test     A (press and RELEASE) run it     B leave (back to driving)
//   ANY BUTTON stops a test at once.
//
// THE SPACE IT NEEDS (the team practises in one corner of a field full of goals): a LANE straight
// ahead of the robot, as wide as the robot plus 4 in each side, from 4 in behind its back to 20 in
// past its front -- and room to spin in place. A FENCE enforces it: if the odometry says the robot
// went more than 4 in sideways or behind where the test started, or past the 20 in lane, the drive
// stops at once. Point the robot down a clear lane before each test.
//
// 1 FEEDFORWARD  — the robot drives forward then back at 2.5, 4, 5.5 and 7 V (about 14 in each
//                  way, inside the lane), then spins at 3 and 5 V. From the
//                  speeds it fits the wheel feedforward kS (volts to get moving) and kV (volts per
//                  in/s), the top wheel speed, and the drive radius the spins act like.
//                  DO THIS FIRST: the PID tests use what it measured.
// 2 TURN PID     — 90-degree turns in place, left then back, at a sweep of heading kP values and
//                  then of kD at the best kP. Each turn is scored on how fast it settles, with a
//                  penalty for overshoot; the best pair is kept.
// 3 DRIVE PID    — 12 in forward then back to the start, the same sweep for the translation
//                  gains. A gain that overshoots into the fence ends the kP sweep there (higher
//                  only overshoots more): the robot is eased back to its start and the kD sweep
//                  goes on.
//
// The tests run on a SECOND Chassis built over the robot's own devices with the gains being tried
// (the robot's Chassis keeps the config's). Nothing is saved: the screen shows the results and
// serial prints them (tag "TUN") with the line to put in src/robots/xdrive_config.hpp.
// The arithmetic is src/common/drive_tune_math.hpp (host-tested).

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <optional>

#include "pros/misc.h"
#include "pros/screen.h"

#include "common/drive_tune_math.hpp"
#include "common/screen_text.hpp"
#include "shulib/chassis/chassis.hpp"
#include "shulib/hal/controller.hpp"
#include "shulib/hal/motor.hpp"
#include "shulib/hal/pros/device_provider.hpp"
#include "shulib/hal/telemetry_sink.hpp"
#include "shulib/math/angle.hpp"
#include "shulib/math/pose2d.hpp"
#include "shulib/math/twist2d.hpp"
#include "shulib/motion/motion_scheduler.hpp"
#include "shulib/robot/robot.hpp"

namespace shulib::bench::xtune {

using drivetune::FfFit;
using drivetune::MoveResult;

// ═══ THE TESTS' NUMBERS ═════════════════════════════════════════════════════════════
// The space (file header): a lane kLaneIn past the robot's front, kFenceIn to each side and behind.
inline constexpr double kLaneIn = 20.0;
inline constexpr double kFenceIn = 4.0;

inline constexpr double kFfVolts[] = {2.5, 4.0, 5.5, 7.0};
inline constexpr double kSpinVolts[] = {3.0, 5.0};
inline constexpr double kFfWindowStart = 0.25;  ///< s: the speed is measured after this ...
inline constexpr double kFfRunTime = 0.8;       ///< s: ... until this,
inline constexpr double kFfFarStop = kLaneIn - 6.0;  ///< in from the start: a forward run cuts power here (it coasts ~3-4 in)
inline constexpr double kFfNearStop = 5.0;           ///< in: a run back toward the start cuts power here (2.0 overran the fence behind at 7 V on the light 2026-12 frame)
inline constexpr double kFfHeadingHoldVoltsPerRad = 12.0;  ///< 5 deg off -> ~1 V of correction
inline constexpr double kFfMinWindow = 0.12;         ///< s: a shorter steady stretch measures nothing
inline constexpr double kSpinWindowStart = 0.5;
inline constexpr double kSpinRunTime = 1.2;
inline constexpr double kTopVolts = 11.0;  ///< the top speed is the fit's speed here (battery sag headroom)

inline constexpr double kHeadingKp[] = {2.0, 3.0, 4.5, 6.0, 8.0, 10.0, 13.0};
inline constexpr double kTranslationKp[] = {2.0, 3.0, 4.5, 6.0, 8.0, 10.0, 13.0};
inline constexpr double kKd[] = {0.0, 0.05, 0.1, 0.2, 0.3, 0.45};
inline constexpr double kTurnDeg = 90.0;
inline constexpr double kDriveIn = 12.0;
inline constexpr double kTurnPenalty = 0.05;   ///< s per degree of overshoot / final error
inline constexpr double kDrivePenalty = 0.10;  ///< s per inch
inline constexpr double kTurnTimeout = 3.0;
inline constexpr double kDriveTimeout = 4.0;

inline constexpr std::uint32_t kBg = 0x101418, kText = 0xF0F0F0, kDim = 0x9AA4AE, kWarn = 0xE8B23A,
                               kGood = 0x5BC46A, kBad = 0xE2564A;

/// What the tuner has found this boot (kept across visits to the screen).
struct Results {
    bool ffDone = false;
    FfFit ff{};
    double topWheelSpeed = 0.0;  ///< in/s at kTopVolts
    double radiusEff = 0.0;      ///< in: the drive radius the spins act like (0 = not measured)
    bool turnDone = false;
    double headingKp = 0.0, headingKd = 0.0, turnScore = 0.0;
    bool driveDone = false;
    double translationKp = 0.0, translationKd = 0.0, driveScore = 0.0;
};

inline Results& results() {
    static Results r;
    return r;
}

/// The tuner. It is ALSO the second Chassis's pacer: each tick it checks for the abort (any
/// button, the robot disabled, the controller gone) and samples the move being measured.
class Tuner final : public motion::ITickPacer {
public:
    Tuner(robot::Robot& r, hal::pros::ProsDeviceProvider& devices, hal::IController& master)
        : r_{r}, devices_{devices}, master_{master} {}

    void run() {
        r_.chassis().cancel();
        paintAll();
        hal::ButtonEdge up{}, down{}, exitBtn{};
        (void)up.update(true), (void)down.update(true), (void)exitBtn.update(true);
        bool aWasDown = true;  // a held A is not a press
        while (true) {
            if (pros::c::competition_is_disabled() != 0) {
                return;
            }
            r_.localizer().update();
            if (exitBtn.update(master_.pressed(hal::ControllerButton::B))) {
                return;
            }
            if (up.update(master_.pressed(hal::ControllerButton::Up))) {
                selected_ = (selected_ + 2) % 3;
                paintMenu();
            }
            if (down.update(master_.pressed(hal::ControllerButton::Down))) {
                selected_ = (selected_ + 1) % 3;
                paintMenu();
            }
            const bool aDown = master_.pressed(hal::ControllerButton::A);
            if (aWasDown && !aDown) {
                runTest(selected_);
                paintAll();
                aWasDown = anyDown();  // a button held from the abort is not a new press
            } else {
                aWasDown = aDown;
            }
            devices_.pacer().pace();
        }
    }

    // ── the pacer: abort check, sampling, then the real tick ──
    void pace() override {
        if (armed_) {
            const char* why = nullptr;
            if (pros::c::competition_is_disabled() != 0) {
                why = "the robot was disabled";
            } else if (!master_.isConnected()) {
                why = "the controller disconnected";
            } else if (anyDown()) {
                why = "a button was pressed";
            }
            if (why != nullptr && cause_ == nullptr) {
                cause_ = why;
            }
            if (cause_ != nullptr && tune_.has_value() && tune_->scheduler().hasActiveMotion()) {
                tune_->cancel();
            }
        }
        if (fenceOn_ && !fenceTripped_) {
            double f = 0.0, l = 0.0;
            offsetFromHome(f, l);
            if (f < -kFenceIn || f > fenceAhead_ || std::fabs(l) > kFenceIn) {
                fenceTripped_ = true;
                if (tune_.has_value() && tune_->scheduler().hasActiveMotion()) {
                    tune_->cancel();
                }
                for (hal::IMotor* m : r_.context().driveMotors()) {
                    m->setVoltage(units::Voltage{0.0});
                }
            }
        }
        if (sampling_) {
            const double p = progress();
            maxProgress_ = p > maxProgress_ ? p : maxProgress_;
        }
        devices_.pacer().pace();
    }

private:
    // ═══ helpers ═══
    [[nodiscard]] bool anyDown() const {
        for (int b = 0; b <= static_cast<int>(hal::ControllerButton::A); ++b) {
            if (master_.pressed(static_cast<hal::ControllerButton>(b))) {
                return true;
            }
        }
        return false;
    }
    [[nodiscard]] double now() const { return r_.context().clock().now().value(); }
    void tick() {
        r_.localizer().update();
        pace();
    }
    void rest(double seconds) {
        const double t0 = now();
        while (now() - t0 < seconds && cause_ == nullptr) {
            tick();
        }
    }
    void stopDrive() {
        for (hal::IMotor* m : r_.context().driveMotors()) {
            m->setVoltage(units::Voltage{0.0});
        }
        r_.chassis().cancel();  // 0 V + brake
    }
    /// The signed motor pattern for a body direction: wheel i gets sign(coefficient_i) x volts.
    /// `turnVolts` adds a spin pattern on top (+ = counter-clockwise), for holding heading.
    void applyPattern(const math::ChassisSpeeds& unit, double volts, double turnVolts = 0.0) {
        const kinematics::WheelSpeeds w = r_.chassis().deps().kinematics->toWheels(unit);
        const kinematics::WheelSpeeds t = r_.chassis().deps().kinematics->toWheels(
            math::ChassisSpeeds{units::Velocity{0.0}, units::Velocity{0.0}, units::AngularVelocity{1.0}});
        const auto sgn = [](double c) { return c > 1e-9 ? 1.0 : (c < -1e-9 ? -1.0 : 0.0); };
        const auto motors = r_.context().driveMotors();
        for (int i = 0; i < w.size() && static_cast<std::size_t>(i) < motors.size(); ++i) {
            motors[static_cast<std::size_t>(i)]->setVoltage(
                units::Voltage{sgn(w[i].value()) * volts + sgn(t[i].value()) * turnVolts});
        }
    }
    /// |coefficient| of the first wheel for a unit body command (sqrt(2)/2 forward, R spinning).
    [[nodiscard]] double coefficient(const math::ChassisSpeeds& unit) const {
        const kinematics::WheelSpeeds w = r_.chassis().deps().kinematics->toWheels(unit);
        return w.size() > 0 ? std::fabs(w[0].value()) : 0.0;
    }
    [[nodiscard]] double forwardTravel(const math::Pose2d& start) const {
        const math::Pose2d p = r_.localizer().pose();
        const double h = start.heading().radians();
        return (p.x().value() - start.x().value()) * std::cos(h) + (p.y().value() - start.y().value()) * std::sin(h);
    }
    /// Where the robot is from the fence's home, in home's frame: forward and left, inches.
    void offsetFromHome(double& forward, double& left) const {
        const math::Pose2d p = r_.localizer().pose();
        const double h = fenceHome_.heading().radians();
        const double dx = p.x().value() - fenceHome_.x().value();
        const double dy = p.y().value() - fenceHome_.y().value();
        forward = dx * std::cos(h) + dy * std::sin(h);
        left = -dx * std::sin(h) + dy * std::cos(h);
    }
    [[nodiscard]] double homeForward() const {
        double f = 0.0, l = 0.0;
        offsetFromHome(f, l);
        return f;
    }
    void setFence(double ahead) {
        fenceHome_ = r_.localizer().pose();
        fenceAhead_ = ahead;
        fenceTripped_ = false;
        fenceOn_ = true;
    }
    [[nodiscard]] double progress() const {
        if (turning_) {
            return sign_ * startPose_.heading().errorTo(r_.localizer().pose().heading()) * 180.0 / 3.14159265358979;
        }
        return sign_ * forwardTravel(startPose_);
    }
    void log(const char* line, bool warn = false) {
        devices_.telemetry().log(warn ? hal::LogLevel::Warn : hal::LogLevel::Info, "TUN", line);
    }

    /// The config the tests run with: the robot's, with the measured feedforward and limits.
    [[nodiscard]] chassis::ChassisConfig baseConfig() const {
        chassis::ChassisConfig c = r_.config().tuning;
        const Results& res = results();
        if (res.ffDone) {
            c.motion.wheelFf = control::FeedforwardGains{.kS = res.ff.kS, .kV = res.ff.kV, .kA = 0.0};
            c.motion.maxWheelSpeed = units::Velocity{res.topWheelSpeed};
            c.motion.maxLinearSpeed = units::Velocity{res.topWheelSpeed * std::sqrt(2.0)};
            const double radius = r_.config().drivetrain.xdrive.driveRadius.value();
            c.motion.maxAngularSpeed = units::AngularVelocity{res.topWheelSpeed / radius};
        }
        if (res.turnDone) {
            c.motion.heading.kP = res.headingKp;
            c.motion.heading.kD = res.headingKd;
        }
        if (res.driveDone) {
            c.motion.translation.kP = res.translationKp;
            c.motion.translation.kD = res.translationKd;
        }
        return c;
    }

    // ═══ the tests ═══
    void runTest(int which) {
        cause_ = nullptr;
        armed_ = true;
        // The lane for the straight tests; for the turns, only drift from the spot.
        setFence(which == 1 ? kFenceIn : kLaneIn);
        if (which == 0) {
            feedforwardTest();
        } else if (which == 1) {
            pidSweep(true);
        } else {
            pidSweep(false);
        }
        armed_ = false;
        sampling_ = false;
        fenceOn_ = false;
        tune_.reset();
        stopDrive();
        if (cause_ == nullptr && fenceTripped_ && which == 0) {
            cause_ = "it reached the fence (see the lane in the header)";
        }
        if (cause_ != nullptr) {
            char line[96];
            std::snprintf(line, sizeof line, "Stopped: %s.", cause_);
            status(line, kBad);
            log(line, true);
        }
        printResultsToSerial();
    }

    /// One constant-voltage run along `unit` (forward or spin), measuring the steady speed (in/s of
    /// travel, or rad/s of turn) between `windowStart` and the end. Returns NaN when it could not.
    double constantVoltRun(const math::ChassisSpeeds& unit, double volts, bool spin, double windowStart,
                           double runTime) {
        const math::Pose2d start = r_.localizer().pose();
        double turned = 0.0;  // rad, unwrapped
        math::Angle lastH = start.heading();
        const double t0 = now();
        double wT = -1.0, wX = 0.0, endT = t0, endX = 0.0;
        while (cause_ == nullptr) {
            // Straight runs hold the start heading (P only): equal volts on every wheel drifted the
            // heading enough to trip the side fence (2026-12-20). Both sides change by the same
            // amount, so the average wheel speed the fit reads is unchanged.
            const double hold =
                spin ? 0.0 : kFfHeadingHoldVoltsPerRad * r_.localizer().pose().heading().errorTo(start.heading());
            applyPattern(unit, volts, hold);
            tick();
            const double t = now() - t0;
            const math::Angle h = r_.localizer().pose().heading();
            turned += lastH.errorTo(h);
            lastH = h;
            const double x = spin ? turned : forwardTravel(start);
            if (wT < 0.0 && t >= windowStart) {
                wT = t;
                wX = x;
            }
            endT = t;
            endX = x;
            const double home = homeForward();
            const bool laneEnd = !spin && ((volts > 0 && home >= kFfFarStop) || (volts < 0 && home <= kFfNearStop));
            if (t >= runTime || laneEnd || fenceTripped_) {
                break;
            }
        }
        stopDrive();
        rest(0.5);
        if (fenceTripped_ && cause_ == nullptr) {
            cause_ = "it reached the fence";
        }
        if (cause_ != nullptr || wT < 0.0 || endT - wT < kFfMinWindow) {
            return std::nan("");
        }
        return std::fabs((endX - wX) / (endT - wT));
    }

    void feedforwardTest() {
        Results& res = results();
        const math::ChassisSpeeds fwd{units::Velocity{1.0}, units::Velocity{0.0}, units::AngularVelocity{0.0}};
        const math::ChassisSpeeds spin{units::Velocity{0.0}, units::Velocity{0.0}, units::AngularVelocity{1.0}};
        const double cFwd = coefficient(fwd);
        const double cSpin = coefficient(spin);  // = the kinematics' drive radius
        double speed[2 * std::size(kFfVolts)];
        double volts[2 * std::size(kFfVolts)];
        std::size_t n = 0;
        char line[160];
        for (double v : kFfVolts) {
            for (double dir : {1.0, -1.0}) {
                std::snprintf(line, sizeof line, "FEEDFORWARD: %s at %.0f V ...", dir > 0 ? "forward" : "back", v);
                status(line, kWarn);
                const double travel = constantVoltRun(fwd, dir * v, false, kFfWindowStart, kFfRunTime);
                if (cause_ != nullptr) {
                    return;
                }
                speed[n] = travel * cFwd;  // the robot's speed -> each wheel's surface speed
                volts[n] = v;
                std::snprintf(line, sizeof line, "ff %s %.1f V: robot %.2f in/s, wheel %.2f in/s",
                              dir > 0 ? "fwd" : "back", v, travel, speed[n]);
                log(line);
                ++n;
            }
        }
        const FfFit fit = drivetune::fitFeedforward(speed, volts, n);
        std::snprintf(line, sizeof line, "ff fit: kS %.3f V, kV %.4f V/(in/s), r2 %.4f, %d points -> %s", fit.kS,
                      fit.kV, fit.r2, fit.points, fit.ok ? "OK" : "REFUSED (not a clean line)");
        log(line, !fit.ok);
        if (!fit.ok) {
            status("Feedforward fit failed - see serial. Not kept.", kBad);
            return;
        }
        // Spins: the drive radius the robot actually turns with.
        double rSum = 0.0;
        int rN = 0;
        for (double v : kSpinVolts) {
            for (double dir : {1.0, -1.0}) {
                std::snprintf(line, sizeof line, "FEEDFORWARD: spinning %s at %.0f V ...", dir > 0 ? "left" : "right", v);
                status(line, kWarn);
                const double omega = constantVoltRun(spin, dir * v, true, kSpinWindowStart, kSpinRunTime);
                if (cause_ != nullptr) {
                    return;
                }
                if (std::isfinite(omega) && omega > 0.05) {
                    const double rEff = drivetune::speedAt(fit, v) / omega;
                    rSum += rEff;
                    ++rN;
                    std::snprintf(line, sizeof line, "spin %.1f V: %.3f rad/s -> acts like drive radius %.2f in (config %.2f)",
                                  v, omega, rEff, cSpin);
                    log(line);
                }
            }
        }
        res.ff = fit;
        res.topWheelSpeed = drivetune::speedAt(fit, kTopVolts);
        res.radiusEff = rN > 0 ? rSum / rN : 0.0;
        res.ffDone = true;
        status("Feedforward measured. Now run TURN PID.", kGood);
    }

    /// One measured move with the given gains. `turn`: a turn of `sign` x 90 deg; else a drive of
    /// `sign` x 24 in along the heading at the start of the sweep (`home`).
    MoveResult measuredMove(bool turn, double sign, double kP, double kD, const math::Pose2d& home) {
        chassis::ChassisConfig c = baseConfig();
        (turn ? c.motion.heading : c.motion.translation).kP = kP;
        (turn ? c.motion.heading : c.motion.translation).kD = kD;
        tune_.reset();
        tune_.emplace(r_.chassis().deps(), *this, c);
        startPose_ = r_.localizer().pose();
        turning_ = turn;
        sign_ = sign;
        maxProgress_ = 0.0;
        sampling_ = true;
        const double t0 = now();
        control::ExitReason why = control::ExitReason::Cancelled;
        if (turn) {
            const math::Angle target = startPose_.heading() + math::Angle::degrees(sign * kTurnDeg);
            why = tune_->turnTo(target, {.timeout = units::Time{kTurnTimeout}});
        } else {
            // Out: 24 in along home's heading from home; back: home itself. Heading held at home's.
            const double h = home.heading().radians();
            const double d = sign > 0 ? kDriveIn : 0.0;
            const math::Pose2d target{units::Length{home.x().value() + d * std::cos(h)},
                                      units::Length{home.y().value() + d * std::sin(h)}, home.heading()};
            why = tune_->moveTo(target, {.timeout = units::Time{kDriveTimeout}});
        }
        sampling_ = false;
        MoveResult m{};
        m.seconds = now() - t0;
        m.settled = why == control::ExitReason::Settled;
        const double goal = turn ? kTurnDeg : kDriveIn;
        m.overshoot = maxProgress_ > goal ? maxProgress_ - goal : 0.0;
        m.finalError = std::fabs(goal - progress());
        tune_->cancel();
        tune_.reset();
        rest(0.3);
        return m;
    }

    /// The score of one gain pair: out and back, averaged.
    double trial(bool turn, double kP, double kD, const math::Pose2d& home) {
        const double penalty = turn ? kTurnPenalty : kDrivePenalty;
        char line[160];
        std::snprintf(line, sizeof line, "%s PID: kP %.2f  kD %.2f ...", turn ? "TURN" : "DRIVE", kP, kD);
        status(line, kWarn);
        const MoveResult a = measuredMove(turn, 1.0, kP, kD, home);
        if (cause_ != nullptr) {
            return 1e9;
        }
        if (fenceTripped_) {
            return fenceTrial(turn, kP, kD, home);
        }
        const MoveResult b = measuredMove(turn, -1.0, kP, kD, home);
        if (cause_ != nullptr) {
            return 1e9;
        }
        if (fenceTripped_) {
            return fenceTrial(turn, kP, kD, home);
        }
        const double s = (drivetune::score(a, penalty) + drivetune::score(b, penalty)) / 2.0;
        const char* unit = turn ? "deg" : "in";
        std::snprintf(line, sizeof line,
                      "%s kP %.2f kD %.2f: out %s %.2f s over %.2f %s err %.2f; back %s %.2f s over %.2f err %.2f -> score %.3f",
                      turn ? "turn" : "drive", kP, kD, a.settled ? "settled" : "TIMEOUT", a.seconds, a.overshoot, unit,
                      a.finalError, b.settled ? "settled" : "TIMEOUT", b.seconds, b.overshoot, b.finalError, s);
        log(line);
        std::snprintf(line, sizeof line, "kP %.2f kD %.2f: %.2f s, over %.1f %s%s", kP, kD, (a.seconds + b.seconds) / 2,
                      (a.overshoot + b.overshoot) / 2, unit, a.settled && b.settled ? "" : " (TIMED OUT)");
        printText(TextSize::Small, 8, 182, kDim, kBg, line, 50);
        return s;
    }

    /// A gain pair that overshot into the fence: logged, scored worst, and the robot eased back to
    /// the sweep's start (slowly, on the safest gains) with the fence re-armed for the next trial.
    double fenceTrial(bool turn, double kP, double kD, const math::Pose2d& home) {
        char line[128];
        std::snprintf(line, sizeof line, "%s kP %.2f kD %.2f: overshot into the FENCE -- stopped, easing back",
                      turn ? "turn" : "drive", kP, kD);
        log(line, true);
        status("Overshot into the fence - easing back...", kBad);
        fenceOn_ = false;
        rest(0.4);
        chassis::ChassisConfig c = baseConfig();
        c.motion.translation = motion::AxisGains{.kP = 2.0};
        c.motion.heading = motion::AxisGains{.kP = 3.0};
        tune_.reset();
        tune_.emplace(r_.chassis().deps(), *this, c);
        (void)tune_->moveTo(home, {.timeout = units::Time{4.0}, .maxLinearSpeed = units::Velocity{8.0},
                                   .maxAngularSpeed = units::AngularVelocity{1.0}});
        tune_->cancel();
        tune_.reset();
        rest(0.3);
        fenceHome_ = home;
        fenceTripped_ = false;
        fenceOn_ = cause_ == nullptr;
        overshotFence_ = true;
        return 1e6;
    }

    void pidSweep(bool turn) {
        Results& res = results();
        if (!res.ffDone) {
            log("PID sweep without a measured feedforward: using the config's (run FEEDFORWARD first)", true);
        }
        const math::Pose2d home = r_.localizer().pose();
        const double* kps = turn ? kHeadingKp : kTranslationKp;
        const std::size_t nKp = turn ? std::size(kHeadingKp) : std::size(kTranslationKp);
        double bestKp = kps[0], bestScore = 1e9;
        double rising = 0;
        double last = 1e9;
        overshotFence_ = false;
        for (std::size_t i = 0; i < nKp; ++i) {
            const double s = trial(turn, kps[i], 0.0, home);
            if (cause_ != nullptr) {
                return;
            }
            if (overshotFence_) {
                break;  // higher kP only overshoots more
            }
            if (s < bestScore) {
                bestScore = s;
                bestKp = kps[i];
            }
            // Two worse scores in a row past the best: higher kP only gets worse. Stop early.
            rising = s > last ? rising + 1 : 0;
            last = s;
            if (rising >= 2 && kps[i] > bestKp) {
                break;
            }
        }
        double bestKd = 0.0;
        for (double kd : kKd) {
            if (kd == 0.0) {
                continue;  // already scored in the kP sweep
            }
            overshotFence_ = false;
            const double s = trial(turn, bestKp, kd, home);
            if (cause_ != nullptr) {
                return;
            }
            if (s < bestScore) {
                bestScore = s;
                bestKd = kd;
            }
        }
        if (turn) {
            res.headingKp = bestKp;
            res.headingKd = bestKd;
            res.turnScore = bestScore;
            res.turnDone = true;
        } else {
            res.translationKp = bestKp;
            res.translationKd = bestKd;
            res.driveScore = bestScore;
            res.driveDone = true;
        }
        char line[96];
        std::snprintf(line, sizeof line, "%s PID done: kP %.2f kD %.2f", turn ? "TURN" : "DRIVE", bestKp, bestKd);
        status(line, bestScore < 10.0 ? kGood : kBad);
        log(line);
    }

    // ═══ the screen and the serial summary ═══
    void status(const char* s, std::uint32_t pen) { printText(TextSize::Small, 8, 202, pen, kBg, s, 50); }

    void paintMenu() {
        const char* rows[3] = {"1 FEEDFORWARD (20 in lane ahead, spins)", "2 TURN PID (turns in place)",
                               "3 DRIVE PID (20 in lane ahead)"};
        for (int i = 0; i < 3; ++i) {
            char line[64];
            std::snprintf(line, sizeof line, "%s %s", i == selected_ ? ">" : " ", rows[i]);
            printText(TextSize::Small, 8, static_cast<std::int16_t>(50 + 18 * i), i == selected_ ? kWarn : kText,
                      kBg, line, 50);
        }
    }

    void paintResults() {
        const Results& res = results();
        char line[96];
        if (res.ffDone) {
            std::snprintf(line, sizeof line, "FF: kS %.2f kV %.4f top %.1f in/s R %.1f", res.ff.kS, res.ff.kV,
                          res.topWheelSpeed, res.radiusEff);
        } else {
            std::snprintf(line, sizeof line, "FF: not measured (config kS %.2f kV %.4f)",
                          r_.config().tuning.motion.wheelFf.kS, r_.config().tuning.motion.wheelFf.kV);
        }
        printText(TextSize::Small, 8, 116, res.ffDone ? kGood : kDim, kBg, line, 50);
        if (res.turnDone) {
            std::snprintf(line, sizeof line, "TURN: heading kP %.2f kD %.2f", res.headingKp, res.headingKd);
        } else {
            std::snprintf(line, sizeof line, "TURN: not tuned (config kP %.2f kD %.2f)",
                          r_.config().tuning.motion.heading.kP, r_.config().tuning.motion.heading.kD);
        }
        printText(TextSize::Small, 8, 134, res.turnDone ? kGood : kDim, kBg, line, 50);
        if (res.driveDone) {
            std::snprintf(line, sizeof line, "DRIVE: translation kP %.2f kD %.2f", res.translationKp,
                          res.translationKd);
        } else {
            std::snprintf(line, sizeof line, "DRIVE: not tuned (config kP %.2f kD %.2f)",
                          r_.config().tuning.motion.translation.kP, r_.config().tuning.motion.translation.kD);
        }
        printText(TextSize::Small, 8, 152, res.driveDone ? kGood : kDim, kBg, line, 50);
    }

    void paintAll() {
        pros::c::screen_set_eraser(kBg);
        pros::c::screen_erase();
        printText(TextSize::Medium, 8, 4, kText, kBg, "DRIVE TUNER");
        printText(TextSize::Small, 8, 28, kDim, kBg, "UP/DOWN pick  A run  B exit  ANY button stops");
        paintMenu();
        paintResults();
        printText(TextSize::Small, 8, 168, kWarn, kBg, "Clear: 20 in ahead, 4 in each side and behind.");
        status("Run 1, then 2, then 3. Results print on serial.", kDim);
    }

    void printResultsToSerial() {
        const Results& res = results();
        const chassis::ChassisConfig c = baseConfig();
        char line[200];
        std::snprintf(line, sizeof line,
                      "FOR xdrive_config.hpp: wheelFf kS %.3f kV %.4f | heading kP %.2f kD %.2f | translation kP %.2f "
                      "kD %.2f",
                      c.motion.wheelFf.kS, c.motion.wheelFf.kV, c.motion.heading.kP, c.motion.heading.kD,
                      c.motion.translation.kP, c.motion.translation.kD);
        log(line);
        std::snprintf(line, sizeof line,
                      "FOR xdrive_config.hpp: maxWheelSpeed %.1f maxLinearSpeed %.1f in/s maxAngularSpeed %.2f rad/s | "
                      "spin radius %.2f in",
                      c.motion.maxWheelSpeed.value(), c.motion.maxLinearSpeed.value(), c.motion.maxAngularSpeed.value(),
                      res.radiusEff);
        log(line);
    }

    robot::Robot& r_;
    hal::pros::ProsDeviceProvider& devices_;
    hal::IController& master_;
    std::optional<chassis::Chassis> tune_{};
    int selected_ = 0;
    bool armed_ = false;
    const char* cause_ = nullptr;
    bool sampling_ = false;
    bool turning_ = false;
    double sign_ = 1.0;
    double maxProgress_ = 0.0;
    math::Pose2d startPose_{};
    // The fence (file header): home, how far ahead it lets the robot go, and whether it tripped.
    bool fenceOn_ = false;
    bool fenceTripped_ = false;
    bool overshotFence_ = false;
    double fenceAhead_ = kLaneIn;
    math::Pose2d fenceHome_{};
};

/// Opens the tuner (static storage: the second Chassis is too big for a task's stack).
inline void runTuner(robot::Robot& r, hal::pros::ProsDeviceProvider& devices, hal::IController& master) {
    static std::optional<Tuner> t;
    t.emplace(r, devices, master);
    t->run();
    t.reset();
}

}  // namespace shulib::bench::xtune
