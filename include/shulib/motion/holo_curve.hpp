#pragma once
//
// HoloCurve â€” the HOLONOMIC curve (2026-12-15, for the team's X-drive): the robot drives the same smooth
// path a curveTo would (curve_path.hpp, built through the author's points) WHILE it turns on its own to
// face `endHeading`. A curveTo always points the nose along the path (pure pursuit, like a car); an
// X-drive or a mecanum drive can slide along a curve facing any way, so here the two are separate:
//
//   * WHERE it goes: each tick the robot is pushed, in the FIELD frame, toward the point a look-ahead
//     (MotionConfig::curve.lookAhead) ahead of its closest point on the path, at the path's own speed
//     plan (slower before bends) -- the curve follower's geometry and speed, none of its steering.
//   * WHICH WAY it faces: a heading blended from the heading it started with to `endHeading`, the
//     shortest way round, by how far along the path the look-ahead point is -- so the turn is spread
//     over the curve (and leads it slightly), never made in place. The heading gains (MotionConfig::
//     heading) chase it.
//   * HOW it ends: in the last curve.handoffDistance of path it hands off to an ordinary MoveToPose to
//     (the last point, endHeading) -- the same stop, arrival check and tolerances as moveTo, so a
//     HoloCurve ends exactly like the Strafe with "End facing" does.
//
// The path is built at the FIRST LIVE tick from the robot's position, leaving toward the first point
// (a holonomic robot needs no run-up along its nose, so "first point behind the robot" is never a
// refusal here). A point's heading, if the author gave one, still shapes the PATH (the direction of
// travel there), never the facing. Refused before moving (TimedOut, one Warn): a path that doubles back
// (checkCurve's Invalid). Stopped when lost: under 1 in of progress along the path in 0.75 s before the
// hand-off. The timeout covers the whole motion. On a tank (no strafe authority) the robot cannot slide:
// the command pipeline's strafe clamp makes that visible ("SFB") and it times out -- use curveTo there.
//
// PROVISIONAL: proven on the host test plant's X-drive stand-in only (the route builder's PREVIEW); the
// robot's own tuning (translation/heading gains, speeds) is what it runs with.

#include <algorithm>
#include <cmath>
#include <optional>
#include <span>

#include "shulib/control/feedforward.hpp"
#include "shulib/control/pid.hpp"
#include "shulib/control/watchdog.hpp"
#include "shulib/diag/debug_record.hpp"
#include "shulib/diag/line_format.hpp"
#include "shulib/math/frame.hpp"
#include "shulib/math/pose2d.hpp"
#include "shulib/motion/command_pipeline.hpp"
#include "shulib/motion/curve_path.hpp"
#include "shulib/motion/motion.hpp"
#include "shulib/motion/motion_config.hpp"
#include "shulib/motion/move_to_pose.hpp"

namespace shulib::motion {

class HoloCurve final : public IMotion {
public:
    /// `points`: 1 to kMaxCurvePoints FIELD points (preconditions: the count, every x and y finite);
    /// `endHeading`: the FIELD heading to end facing; `timeout` 0 = the config's default.
    HoloCurve(const MotionDeps& deps, std::span<const CurvePoint> points, math::Angle endHeading,
              const MotionConfig& config = {}, double timeout = 0.0)
        : deps_{deps},
          cfg_{config},
          endHeading_{endHeading},
          timeout_{timeout > 0.0 ? timeout : config.defaultTimeout},
          path_{checkedPoints(points), false},
          firstX_{points.front().x.value()},
          firstY_{points.front().y.value()},
          pidH_{control::PidConfig{.kP = config.heading.kP, .kI = config.heading.kI, .kD = config.heading.kD,
                                   .integralLimit = config.heading.integralLimit},
                deps.validatedClock()},
          ff_{config.wheelFf},
          watchdog_{timeout > 0.0 ? timeout : config.defaultTimeout, deps.ctx->clock()} {
        cfg_.validate();
        SHULIB_PRECONDITION(std::isfinite(timeout) && timeout >= 0.0, "HoloCurve: timeout must be finite and >= 0");
    }

    void start() override {
        pidH_.reset();
        watchdog_.start();
        end_.reset();
        reason_ = control::ExitReason::Running;
        state_ = MotionState::WaitingForEstimate;
        everLive_ = false;
        s_ = 0.0;
        progressS_ = 0.0;
        progressT_ = 0.0;
        hasTick_ = false;
    }

    [[nodiscard]] control::ExitReason tick() override {
        SHULIB_PRECONDITION(state_ != MotionState::Idle, "HoloCurve::tick: start() not called");
        if (reason_ != control::ExitReason::Running) {
            return reason_;
        }
        chassis::RobotContext& ctx = *deps_.ctx;
        localization::Localizer& loc = *deps_.localizer;
        const units::Time now = ctx.clock().now();
        const double dt = hasTick_ ? now.value() - lastT_ : 0.0;
        lastT_ = now.value();
        hasTick_ = true;
        // 1. the watchdog first, every tick: the WHOLE motion's budget (the end's own is never first)
        if (watchdog_.expired()) {
            if (end_) {
                end_->cancel();
            }
            return exitTimedOut("holo curve: out of time");
        }
        // 2. the end phase: once handed off, the end MoveToPose's verdict is this motion's
        if (end_) {
            reason_ = end_->tick();
            state_ = end_->state();
            return reason_;
        }
        const bool live = loc.qualityClass() != localization::Localizer::Quality::Uninitialized;
        if (!live && !everLive_) {
            stopMotors();
            return control::ExitReason::Running;
        }
        const math::Pose2d pose = loc.pose();
        if (!everLive_) {
            everLive_ = true;
            state_ = MotionState::Running;
            if (!buildPath(pose, now)) {
                return reason_;
            }
        }
        // 3. where the robot is along the path (forward only), and the hand-off
        s_ = path_.project(pose, s_, cfg_.curve.searchWindow);
        if (path_.length() - s_ <= cfg_.curve.handoffDistance) {
            const CurveSample e = path_.at(path_.length());
            end_.emplace(deps_, math::Pose2d{units::Length{e.x}, units::Length{e.y}, endHeading_}, cfg_, timeout_);
            end_->start();
            reason_ = end_->tick();
            state_ = end_->state();
            return reason_;
        }
        // 4. lost: no progress along the path
        if (s_ - progressS_ >= 1.0) {
            progressS_ = s_;
            progressT_ = now.value();
        } else if (now.value() - progressT_ > kLostTime) {
            return exitTimedOut("holo curve: lost (under 1 in of progress in 0.75 s)");
        }
        // 5. the command: toward the look-ahead point at the planned speed, turning toward the blend
        const CurveSample c = path_.lookAheadPoint(s_, cfg_.curve.lookAhead);
        const double dx = c.x - pose.x().value();
        const double dy = c.y - pose.y().value();
        const double d = std::hypot(dx, dy);
        const double v = std::min(path_.speedLimitAt(s_), cfg_.maxLinearSpeed.value());
        const double vx = d > 1e-6 ? v * dx / d : 0.0;
        const double vy = d > 1e-6 ? v * dy / d : 0.0;
        const double frac = std::clamp((s_ + cfg_.curve.lookAhead) / path_.length(), 0.0, 1.0);
        const math::Angle want = startHeading_ + math::Angle::radians(turn_ * frac);
        const double errH = pose.heading().errorTo(want);
        const double w = pidH_.update(0.0, -errH);
        const CommandOutcome cmd = applyCommandPipeline(
            deps_, cfg_, ff_,
            math::ChassisSpeeds{units::Velocity{vx}, units::Velocity{vy}, units::AngularVelocity{w}},
            math::Frame::Field, pose.heading());
        tickHealthObservables(deps_, false);
        hal::emitRecord(ctx.telemetry(), [&] {
            diag::DebugRecord r;
            r.t = now;
            r.dt = units::Time{dt};
            r.targetPose = math::Pose2d{units::Length{c.x}, units::Length{c.y}, want};
            r.measuredPose = pose;
            r.errorX = units::Length{dx};
            r.errorY = units::Length{dy};
            r.errorHeading = units::AngleDim{errH};
            r.wheelCount = deps_.kinematics->wheelCount();
            r.activeCommandState = static_cast<std::uint8_t>(state_);
            r.commanded = math::robotToField(cmd.body, pose.heading());
            r.strafeFallbackActive = cmd.strafeFallback;
            return r;
        });
        return control::ExitReason::Running;
    }

    void cancel() override {
        if (state_ == MotionState::Idle) {
            return;
        }
        applyCancelSafeState(*deps_.ctx);
        if (reason_ != control::ExitReason::Running) {
            return;
        }
        if (end_) {
            end_->cancel();
        }
        reason_ = control::ExitReason::Cancelled;
        state_ = MotionState::Cancelled;
    }

    [[nodiscard]] control::ExitReason exitReason() const noexcept override { return reason_; }
    [[nodiscard]] MotionState state() const noexcept override { return state_; }
    [[nodiscard]] const char* name() const noexcept override { return "HoloCurve"; }
    /// The built path (valid after the first live tick): a tool or a test reads it.
    [[nodiscard]] const CurvePath& path() const noexcept { return path_; }

private:
    static constexpr double kLostTime = 0.75;  ///< s without 1 in of progress before the hand-off: lost

    [[nodiscard]] static std::span<const CurvePoint> checkedPoints(std::span<const CurvePoint> points) {
        SHULIB_PRECONDITION(!points.empty() && points.size() <= kMaxCurvePoints,
                            "HoloCurve: a holo curve takes 1 to 16 points");
        for (const CurvePoint& p : points) {
            SHULIB_PRECONDITION(std::isfinite(p.x.value()) && std::isfinite(p.y.value()),
                                "HoloCurve: every point's x and y must be finite");
        }
        return points;
    }

    /// The first live tick: the path from here, leaving toward the first point; false = refused.
    bool buildPath(const math::Pose2d& pose, units::Time now) {
        const double px = pose.x().value();
        const double py = pose.y().value();
        const double toFirst = std::hypot(firstX_ - px, firstY_ - py) > 1e-9 ? std::atan2(firstY_ - py, firstX_ - px)
                                                                              : pose.heading().radians();
        path_.build(math::Pose2d{pose.x(), pose.y(), math::Angle::radians(toFirst)}, cfg_.curve,
                    cfg_.maxLinearSpeed.value(), cfg_.maxAngularSpeed.value());
        const CurveCheck check = checkCurve(path_, cfg_.curve);
        namespace lf = diag::lineformat;
        if (check.verdict == CurveVerdict::Invalid) {
            lf::Line line;
            line.appendLiteral("holo ");
            appendCurveCheckWords(line, check, cfg_.curve);
            deps_.ctx->telemetry().log(hal::LogLevel::Warn, "MOT", line.view());
            exitTimedOut("holo curve refused before moving");
            return false;
        }
        startHeading_ = pose.heading();
        turn_ = startHeading_.errorTo(endHeading_);
        progressT_ = now.value();
        lf::Line line;
        line.appendLiteral("holo curve: ");
        lf::appendNum(line, path_.length(), 1, 1);
        line.appendLiteral(" in, turning ");
        lf::appendNum(line, turn_ * 180.0 / math::Angle::kPi, 1, 1);
        line.appendLiteral(" deg to face ");
        lf::appendNum(line, endHeading_.degrees(), 1, 1);
        deps_.ctx->telemetry().log(hal::LogLevel::Info, "MOT", line.view());
        return true;
    }

    void stopMotors() {
        for (hal::IMotor* m : deps_.ctx->driveMotors()) {
            m->setVoltage(units::Voltage{0.0});
        }
    }

    control::ExitReason exitTimedOut(const char* why) {
        stopMotors();
        reason_ = control::ExitReason::TimedOut;
        state_ = MotionState::TimedOut;
        deps_.faults->raise(diag::FaultCode::MotionTimeout, name(), why);
        return reason_;
    }

    MotionDeps deps_;
    MotionConfig cfg_;
    math::Angle endHeading_;
    double timeout_;
    CurvePath path_;
    double firstX_;
    double firstY_;
    control::Pid pidH_;
    control::Feedforward ff_;
    control::Watchdog watchdog_;
    std::optional<MoveToPose> end_{};
    math::Angle startHeading_{};
    double turn_ = 0.0;  ///< the turn to make (rad, shortest way, from the start heading)
    double s_ = 0.0;     ///< arc length reached (in)
    double progressS_ = 0.0;
    double progressT_ = 0.0;
    double lastT_ = 0.0;
    bool hasTick_ = false;
    bool everLive_ = false;
    control::ExitReason reason_ = control::ExitReason::Running;
    MotionState state_ = MotionState::Idle;
};

}  // namespace shulib::motion
