#pragma once
//
// xdrive_auton.hpp — the X-drive's AUTONOMOUS ROUTE, started from the controller (2026-12-14).
//
// In the X-drive program's driver control, press and RELEASE A: the screen counts down 3 s ("STEP
// BACK"), then the route below runs. ANY controller button (or the robot being disabled, or the
// controller disconnecting) stops it at once. When it ends, the screen says how it went; press any
// button to go back to driving. No competition switch is needed.
//
// The run goes through competition::runAuton -- the call a competition program's autonomous()
// makes: the robot's pose is set to the route's START first, the 60 s skills schedule applies
// (stopped at 57 s, everything off at 59 s), and the drive brakes at the end. The Chassis is built
// with the RunGuard as its pacer (xdrive_program.cpp), and AbortPacer below sits under the guard,
// so a button press reaches a running motion within one 10 ms tick.
//
// THE ROUTE is the route maker's "skills" (src/team/skills_route.cpp; replaced 2026-12-14), copied here for the X-drive
// WITHOUT ITS TWO CLAW STEPS -- this robot has no claw. Change it here (the route maker writes only
// skills_route.cpp, which only robot one's and robot two's programs use).
//
// A start-of-run release (not a press) because a HELD button aborts the countdown.

#include <cstdint>
#include <cstdio>
#include <span>

#include "pros/misc.h"
#include "pros/screen.h"

#include "common/screen_text.hpp"
#include "shulib/chassis/routine.hpp"
#include "shulib/competition/auton_registry.hpp"
#include "shulib/competition/match_runner.hpp"
#include "shulib/hal/controller.hpp"
#include "shulib/hal/mechanism.hpp"
#include "shulib/hal/telemetry_sink.hpp"
#include "shulib/math/angle.hpp"
#include "shulib/motion/motion_scheduler.hpp"
#include "shulib/robot/robot.hpp"
#include "shulib/sequence/run_guard.hpp"
#include "shulib/units/literals.hpp"

namespace shulib::bench::xauton {

using namespace units::literals;

// ═══ THE ROUTE ("skills", from the route maker, without the claw; replaced 2026-12-14) ═════
inline chassis::RoutineResult skillsSteps(competition::AutonContext& ctx) {
    chassis::Routine r{ctx, "skills"};

    // (Route maker steps 1 and 2 — claw "closed", then "open" — left out: the X-drive has no claw.)

    // Step 3 — CURVE through (-33.892, -1.127), (-24, -21.673) in, ending at (-24, -24) in.
    r.curveTo({{-33.892_in, -1.127_in}, {-24_in, -21.673_in}, {-24_in, -24_in}});

    // Step 4 — CURVE through (-44.793, -43.685), (-60, -36), (-60, -22.826), (-55.066, -8.57), (-30.957,
    //   -12), (-27.393, -32.469), (-41.02, -42.113), (-38.713, -56.369), (-22.885, -61.61), (-6.638,
    //   -55.635), (-3.493, -42.532), (-12, -33.727) in, ending at (-22.361, -24) in.
    r.curveTo({{-44.793_in, -43.685_in}, {-60_in, -36_in}, {-60_in, -22.826_in}, {-55.066_in, -8.57_in},
               {-30.957_in, -12_in}, {-27.393_in, -32.469_in}, {-41.02_in, -42.113_in}, {-38.713_in, -56.369_in},
               {-22.885_in, -61.61_in}, {-6.638_in, -55.635_in}, {-3.493_in, -42.532_in}, {-12_in, -33.727_in},
               {-22.361_in, -24_in}});

    return r.result();
}

/// The route's entry: its start (the route maker's), the 60 s skills schedule.
inline competition::AutonEntry skillsEntry() {
    competition::AutonEntry e{};
    e.name = "skills";
    e.kind = competition::AutonKind::Skills;
    e.routine = &skillsSteps;
    // Back against the left wall: the wall's inner face is at -70.205 in and the X-drive is a 19.5 in square
    // (35-hole C-channel + 1 in each side), so its centre is 9.75 in out: -60.455 (was -62.705, a 15 in robot's).
    e.start = competition::StartPose::field(-60.455_in, 0_in, 0_deg);  // facing 0 deg (toward the right wall)
    e.endActionAt = 57_s;  // still running at 57 s? it is stopped, and the end action (a brake) starts
    e.hardStopAt = 59_s;   // everything stops, 1 s before the run's 60 s
    return e;
}
inline constexpr units::Time kSkillsPeriod{60.0};
inline constexpr double kCountdownS = 3.0;

// ═══ THE ABORT: a layer of the Chassis's pacer chain, under the RunGuard ═════════════════
/// Chassis -> RunGuard -> AbortPacer -> the provider's tick pacer. While armed, each tick it checks
/// the robot is enabled, the controller connected and no controller button down; the first failure
/// is latched as the cause and asks the guard to abandon the run (every motion cut before the next
/// tick). Disarmed, it only passes the tick on.
class AbortPacer final : public motion::ITickPacer {
public:
    explicit AbortPacer(motion::ITickPacer& inner) noexcept : inner_{&inner} {}
    void attach(sequence::RunGuard& guard, const hal::IController& master) noexcept {
        guard_ = &guard;
        master_ = &master;
    }
    void arm() noexcept {
        armed_ = true;
        cause_ = nullptr;
    }
    void disarm() noexcept { armed_ = false; }
    [[nodiscard]] const char* cause() const noexcept { return cause_; }

    void pace() override {
        if (armed_ && master_ != nullptr) {
            const char* why = nullptr;
            if (pros::c::competition_is_disabled() != 0) {
                why = "the robot was disabled";
            } else if (!master_->isConnected()) {
                why = "the controller disconnected";
            } else {
                for (int b = 0; b <= static_cast<int>(hal::ControllerButton::A); ++b) {
                    if (master_->pressed(static_cast<hal::ControllerButton>(b))) {
                        why = "a controller button was pressed";
                        break;
                    }
                }
            }
            if (why != nullptr) {
                if (cause_ == nullptr) {
                    cause_ = why;
                }
                if (guard_ != nullptr) {
                    guard_->requestAbandon();
                }
            }
        }
        inner_->pace();
    }

private:
    motion::ITickPacer* inner_;
    sequence::RunGuard* guard_ = nullptr;
    const hal::IController* master_ = nullptr;
    bool armed_ = false;
    const char* cause_ = nullptr;
};

// ═══ THE SCREEN ═══════════════════════════════════════════════════════════════════════
inline constexpr std::uint32_t kBg = 0x101418, kText = 0xF0F0F0, kDim = 0x9AA4AE, kWarn = 0xE8B23A,
                               kGood = 0x5BC46A, kBad = 0xE2564A;

inline void paintTitle(const char* big, std::uint32_t pen) {
    pros::c::screen_set_eraser(kBg);
    pros::c::screen_erase();
    printText(TextSize::Medium, 8, 8, pen, kBg, "AUTON: skills (X-drive)");
    printText(TextSize::Large, 8, 50, pen, kBg, big);
}

/// The countdown, the run and its result. The caller has stopped driver control (no motion active).
/// Returns when the result has been read (any button) or the robot is disabled.
inline void runOnce(robot::Robot& r, sequence::RunGuard& guard, AbortPacer& abort,
                    const hal::IController& master, hal::ITelemetrySink& log) {
    chassis::Chassis& ch = r.chassis();
    hal::IClock& clock = r.context().clock();
    const competition::AutonEntry entry = skillsEntry();
    char line[192];

    // ── THE COUNTDOWN: nothing moves; any button stops it ──
    abort.arm();
    paintTitle("STEP BACK", kWarn);
    printText(TextSize::Small, 8, 110, kDim, kBg, "Starts in 3 s. ANY BUTTON stops it.");
    printText(TextSize::Small, 8, 130, kDim, kBg, "Back on the left wall, centred, facing 0 deg.");
    const double t0 = clock.now().value();
    int shown = -1;
    while (abort.cause() == nullptr && clock.now().value() - t0 < kCountdownS) {
        const int left = static_cast<int>(kCountdownS - (clock.now().value() - t0)) + 1;
        if (left != shown) {
            shown = left;
            std::snprintf(line, sizeof line, "%d", left);
            printText(TextSize::Large, 380, 50, kWarn, kBg, line, 3);
        }
        ch.wait(units::Time{0.01});
    }

    competition::AutonRunResult res{};
    bool ran = false;
    if (abort.cause() == nullptr) {
        paintTitle("RUNNING", kGood);
        printText(TextSize::Small, 8, 110, kDim, kBg, "ANY BUTTON stops it.");
        log.log(hal::LogLevel::Info, "XAU", "skills: started from the controller (A)");
        res = competition::runAuton(ch, guard, entry, nullptr, log, std::span<hal::IMechanism* const>{},
                                    kSkillsPeriod);
        ran = true;
    }
    abort.disarm();
    ch.cancel();  // 0 V + brake, whatever happened

    // ── THE RESULT ──
    const bool stopped = abort.cause() != nullptr;
    const bool good = ran && !stopped && res.outcome == competition::AutonRunOutcome::RoutineRan
                      && res.routine.ok && !res.guard.scoringCut;
    paintTitle(!ran ? "NOT STARTED" : (good ? "DONE" : "STOPPED"), good ? kGood : kBad);
    if (stopped) {
        std::snprintf(line, sizeof line, "Stopped: %s.", abort.cause());
    } else if (res.outcome == competition::AutonRunOutcome::Refused
               || res.outcome == competition::AutonRunOutcome::NotStarted) {
        std::snprintf(line, sizeof line, "%.60s", res.why);
    } else if (!res.routine.ok) {
        std::snprintf(line, sizeof line, "Step %d (%.20s) failed.", res.routine.stoppedAt,
                      res.routine.stoppedName);
    } else if (res.guard.scoringCut) {
        std::snprintf(line, sizeof line, "Cut at 57 s (ran out of time).");
    } else {
        std::snprintf(line, sizeof line, "All %d steps finished.", res.routine.completed);
    }
    printText(TextSize::Small, 8, 110, kText, kBg, line, 50);
    if (ran) {
        const math::Pose2d p = ch.pose();
        std::snprintf(line, sizeof line, "Ended at X %.1f  Y %.1f in  H %.1f deg", p.x().value(),
                      p.y().value(), p.heading().degrees());
        printText(TextSize::Small, 8, 130, kDim, kBg, line, 50);
        std::snprintf(line, sizeof line, "Steps done %d of %d.", res.routine.completed, res.routine.steps);
        printText(TextSize::Small, 8, 150, kDim, kBg, line, 50);
    }
    printText(TextSize::Small, 8, 200, kWarn, kBg, "Press any button to go back to driving.");
    std::snprintf(line, sizeof line, "skills: %s -- %s",
                  !ran ? "NOT STARTED" : (good ? "DONE" : "STOPPED"),
                  stopped ? abort.cause() : (ran ? competition::autonRunOutcomeWord(res.outcome) : ""));
    log.log(good ? hal::LogLevel::Info : hal::LogLevel::Warn, "XAU", line);

    // Wait for every button to be up (the one that stopped it), then for a press, then its release.
    const auto anyDown = [&master] {
        for (int b = 0; b <= static_cast<int>(hal::ControllerButton::A); ++b) {
            if (master.pressed(static_cast<hal::ControllerButton>(b))) {
                return true;
            }
        }
        return false;
    };
    int phase = 0;  // 0: wait all up, 1: wait a press, 2: wait its release
    while (phase < 3 && pros::c::competition_is_disabled() == 0) {
        const bool down = anyDown();
        if ((phase == 0 && !down) || (phase == 1 && down) || (phase == 2 && !down)) {
            ++phase;
        }
        ch.wait(units::Time{0.01});
    }
}

}  // namespace shulib::bench::xauton
