#pragma once
// xdrive_tags_plan.hpp — the DECISIONS of the AprilTag goal test (xdrive_tags.hpp), with no PROS in
// them so test/xdrive_tags_plan_test.cpp can run them against a simulated robot (2026-12-21).
//
// Goals by tag: 0 (centre) -> 3 -> 2 -> 0 -> ... until stopped. For each: find the tag, face it, hold that heading and strafe the tag to
// the middle of the picture, drive in, stop with the FRONT DISTANCE SENSOR at 1 in, back up 5 in.
//
// FINDING IT: the camera first read a tag at 25 in on the field (2026-12-21), and the goals are farther
// apart than that. So the first goal is crept up to, straight ahead; for the next ones the robot turns
// toward where the field drawing puts the goal, then drives there slowly, panning left and right, until
// the tag shows. Where the goals are is re-taken from each goal it touches, so drift does not add up.
// If the tag has not shown 14 in from there, it looks once all the way round, then stops.
//
// DRIVING IN: it stands still and strafes until the tag is centred, then COMMITS: the heading is held to
// the goal and losing the tag no longer matters. Goals 3 and 2 are 6 in lower than goal 0 (2026-12-21):
// their tag drops out of the picture about 12 in away, and about 3 in away the front sensor sees over
// them too. So the camera hands over to the front sensor, and the sensor, once it has read under 6 in,
// to the odometry for what is left of that reading.
//
// The tag's place is kept in the odometry's frame, so a missed picture still steers. Units: inches, radians, seconds; body +x forward, +y LEFT,
// + turn counter-clockwise; image x grows to the RIGHT, 320 x 240.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace shulib::bench::xtags {

inline constexpr std::array<int, 3> kOrder{0, 3, 2};
/// Each goal of kOrder on the field (in), from the drawing: x away from the start wall, y left. The run
/// starts at (-64, 0) facing goal 0.
struct Spot {
    double x, y;
};
inline constexpr std::array<Spot, 3> kGoals{{{0.0, 0.0}, {-23.5, -47.1}, {-47.1, -23.5}}};
inline constexpr double kGoalRadiusIn = 2.81;
inline constexpr double kStopGapIn = 1.0;       ///< front sensor reading to stop at
inline constexpr double kBackUpIn = 5.0;
inline constexpr double kFrontIn = 6.0;         ///< frame's front face ahead of the centre (12 in frame)
inline constexpr double kCameraFwdIn = 5.0;     ///< lens ahead of the centre: ESTIMATE, not measured
/// The side the camera's corners mark: Circle21h7's inner square, 5 of its 9 modules, 0.87 in on the
/// team's printed sheet. If ranges on the screen read ~30 % short, the corners are the black ring's: 1.21.
inline constexpr double kTagSideIn = 0.87;
inline constexpr double kFxPx = 212.3, kFyPx = 195.8;  ///< 74 x 63 deg over 320 x 240 (camera_geometry.hpp)
inline constexpr double kPi = 3.14159265358979;

inline double wrap(double a) { return std::remainder(a, 2.0 * kPi); }

/// One tag as the camera saw it. bearing: + = LEFT of the middle of the picture.
struct Sight {
    bool seen = false;
    double bearing = 0.0;
    double range = 0.0;  ///< from the camera
};

/// Four corners (x0,y0 .. x3,y3) to a bearing and a range; not seen if they are not a tag's shape.
inline Sight fromCorners(const std::array<int, 8>& c) {
    double u = 0.0;
    double side = 0.0;
    for (std::size_t i = 0; i < 4; ++i) {
        const std::size_t j = (i + 1) % 4;
        u += c[2 * i] / 4.0;
        // Each pixel axis scaled by its own focal length: the side as an angle's tangent.
        side += std::hypot((c[2 * j] - c[2 * i]) / kFxPx, (c[2 * j + 1] - c[2 * i + 1]) / kFyPx) / 4.0;
    }
    if (u < 0.0 || u > 320.0 || side < 0.01) {  // under ~2 px: noise
        return {};
    }
    const double tanB = (160.0 - u) / kFxPx;
    return {true, std::atan(tanB), kTagSideIn / side * std::hypot(1.0, tanB)};
}

struct In {
    double t = 0.0;
    double x = 0.0, y = 0.0, h = 0.0;  ///< odometry
    bool polled = false;               ///< the camera was read this tick
    Sight tag{};                       ///< the WANTED tag, when polled
    double front = NAN, back = NAN;    ///< distance sensors, NAN = no confident reading
};

struct Out {
    double v = 0.0, vy = 0.0, w = 0.0;  ///< forward, left, counter-clockwise
};

enum class Phase : std::uint8_t { Look, Creep, Turn, Pan, Search, Face, Approach, BackUp, Failed };
inline const char* phaseWord(Phase p) {
    switch (p) {
        case Phase::Look: return "LOOKING";
        case Phase::Creep: return "CREEPING";
        case Phase::Turn: return "TURNING";
        case Phase::Pan: return "PANNING";
        case Phase::Search: return "SEARCHING";
        case Phase::Face: return "FACING";
        case Phase::Approach: return "DRIVING IN";
        case Phase::BackUp: return "BACKING UP";
        case Phase::Failed: return "STOPPED";
    }
    return "";
}

class Tracker {
public:
    [[nodiscard]] int wanted() const { return kOrder[goal_]; }
    [[nodiscard]] Phase phase() const { return phase_; }
    [[nodiscard]] const char* why() const { return why_; }
    [[nodiscard]] int reached() const { return reached_; }

    Out step(const In& in) {
        if (!started_) {
            started_ = true;
            field_ = in.h;  // it starts facing goal 0: this heading is the field's 0
            gx_ = in.x + 64.0 * std::cos(in.h);
            gy_ = in.y + 64.0 * std::sin(in.h);
            enter(Phase::Look, in);
        }
        if (in.polled) {
            hits_ = in.tag.seen ? hits_ + 1 : std::max(0, hits_ - 1);
            if (in.tag.seen) {
                lastSeen_ = in.t;
                const double a = in.h + in.tag.bearing;
                tx_ = in.x + kCameraFwdIn * std::cos(in.h) + in.tag.range * std::cos(a);
                ty_ = in.y + kCameraFwdIn * std::sin(in.h) + in.tag.range * std::sin(a);
            }
        }
        // Several pictures: one alone can be a false reading, and the first come while still turning.
        const bool found = hits_ >= 5;
        const double inPhase = in.t - since_;
        const double moved = std::hypot(in.x - x0_, in.y - y0_);
        const double unseen = in.t - lastSeen_;
        // The wanted tag from the robot's centre, by odometry since it was last seen.
        const double fwd = (tx_ - in.x) * std::cos(in.h) + (ty_ - in.y) * std::sin(in.h);
        const double left = -(tx_ - in.x) * std::sin(in.h) + (ty_ - in.y) * std::cos(in.h);
        const double holdTurn = std::clamp(4.0 * wrap(hold_ - in.h), -1.0, 1.0);

        // Where the drawing says the next goal is, from the robot's centre.
        const double goalFar = std::hypot(gx_ - in.x, gy_ - in.y);
        const double goalDir = std::atan2(gy_ - in.y, gx_ - in.x);

        switch (phase_) {
            case Phase::Look:
                if (found) {
                    enter(Phase::Face, in);
                } else if (inPhase > 1.0) {
                    enter(Phase::Creep, in);
                }
                return {};
            case Phase::Creep:  // the first goal only: it is straight ahead, maybe too far to read yet
                if (found) {
                    enter(Phase::Face, in);
                    return {};
                }
                if (moved > 40.0 || in.front < 10.0 || inPhase > 10.0) {
                    enter(Phase::Search, in);
                    return {};
                }
                return {hits_ > 0 ? 0.0 : 8.0, 0.0, holdTurn};
            case Phase::Turn: {
                if (found) {
                    enter(Phase::Face, in);
                    return {};
                }
                const double off = wrap(goalDir - in.h);
                if (std::abs(off) < 0.12) {
                    enter(Phase::Pan, in);
                    return {};
                }
                if (inPhase > 8.0) {
                    return fail("could not turn to the next goal", in);
                }
                return {0.0, 0.0, hits_ > 0 ? 0.0 : std::copysign(std::clamp(2.5 * std::abs(off), 0.3, 1.5), off)};
            }
            case Phase::Pan: {
                if (found) {
                    enter(Phase::Face, in);
                    return {};
                }
                if (goalFar < kFrontIn + kGoalRadiusIn + 14.0 || in.front < 6.0 || inPhase > 25.0) {
                    enter(Phase::Search, in);
                    return {};
                }
                if (hits_ > 0) {
                    return {};  // something showed: hold still and look again
                }
                // Ahead, left, ahead, right: 0.9 s each, so most pictures are taken with the turn stopped
                // (a steady sweep read tag 3 only 14 in away), while it keeps sliding toward the goal.
                constexpr std::array<double, 4> kLook{0.0, 0.40, 0.0, -0.40};
                const double aim = goalDir + kLook[static_cast<std::size_t>(inPhase / 0.9) % 4];
                const double rel = goalDir - in.h;
                return {kPanSpeed * std::cos(rel), kPanSpeed * std::sin(rel),
                        std::clamp(5.0 * wrap(aim - in.h), -1.2, 1.2)};
            }
            case Phase::Search:
                turned_ += wrap(lastH_ - in.h);
                lastH_ = in.h;
                if (found) {
                    enter(Phase::Face, in);
                    return {};
                }
                if (turned_ > 2.0 * kPi + 0.3) {
                    return fail("tag not seen in a full turn", in);
                }
                if (inPhase > 30.0) {
                    return fail("the search turn took too long", in);
                }
                return {0.0, 0.0, hits_ > 0 ? 0.0 : -0.5};  // right, slowly: a fast turn blurs the tag
            case Phase::Face: {
                if (unseen > 2.0) {
                    return lost(in);
                }
                const double off = std::atan2(left, fwd);
                if (std::abs(off) < 0.06) {
                    enter(Phase::Approach, in);  // holds this heading; the strafe does the rest
                    return {};
                }
                if (inPhase > 5.0) {
                    return fail("could not turn to face the tag", in);
                }
                return {0.0, 0.0, std::copysign(std::clamp(2.5 * std::abs(off), 0.45, 0.8), off)};
            }
            case Phase::Approach: {
                const double tagGap = fwd - kFrontIn;  // the camera's idea of the gap
                // The front sensor's idea, carried on by odometry from its last reading.
                const double along = in.x * std::cos(hold_) + in.y * std::sin(hold_);
                double est = frontRead_ - (along - frontAt_);
                // Under 6 in, a jump back out is the sensor looking over the goal: not believed.
                const bool believed = !std::isnan(in.front) && !(est < 6.0 && in.front > est + 2.0);
                if (believed) {
                    est = frontRead_ = in.front;
                    frontAt_ = along;
                    frontOk_ = in.t;
                }
                const bool carried = est < 6.0;  // false when the sensor has never read (NAN)
                if (est <= kStopGapIn + 0.1) {
                    if (tagGap > 6.0) {
                        return fail("something is in front of the goal", in);
                    }
                    ++reached_;
                    nextGoal(in);
                    enter(Phase::BackUp, in);
                    return {};
                }
                if (tagGap < 6.0 && !believed && !carried && in.t - frontOk_ > 0.15) {
                    return fail("front sensor does not see the goal", in);  // never drives in blind
                }
                if (tagGap < -3.0) {
                    return fail("missed the goal: never came to 1 in", in);
                }
                if (inPhase > 15.0) {
                    return fail("driving in took too long", in);
                }
                // Looser far out, where one pixel is ~0.15 in and it goes on correcting while it drives.
                const double slack = std::max(0.4, 0.04 * fwd);
                if (!committed_) {
                    if (unseen > 2.0) {
                        return lost(in);
                    }
                    if (std::abs(left) > slack) {
                        lined_ = in.t;
                    }
                    committed_ = in.t - lined_ > 0.25;  // centred, and staying there
                }
                const double gap = believed || carried ? std::min(est, std::max(tagGap, kStopGapIn)) : tagGap;
                return {committed_ ? std::clamp(1.5 * (gap - kStopGapIn), 2.0, 14.0) : 0.0,
                        // At least 3 in/s: slower than about 1.5, the wheels do not turn at all.
                        std::abs(left) < 0.6 * slack ? 0.0
                                                     : std::copysign(std::clamp(2.0 * std::abs(left), 3.0, 10.0), left),
                        holdTurn};
            }
            case Phase::BackUp:
                if (moved > kBackUpIn - 0.2 || in.back < 2.0) {
                    goal_ = (goal_ + 1) % kOrder.size();
                    retries_ = 0;
                    hits_ = 0;
                    enter(Phase::Turn, in);
                    return {};
                }
                if (inPhase > 4.0) {
                    return fail("could not back up", in);
                }
                return {-std::clamp(3.0 * (kBackUpIn - moved), 2.0, 8.0), 0.0, holdTurn};
            case Phase::Failed:
                return {};
        }
        return {};
    }

private:
    static constexpr double kPanSpeed = 4.0;  ///< in/s
    /// At a goal: the next one's place, measured from this one rather than from the start.
    void nextGoal(const In& in) {
        const double reach = kFrontIn + kStopGapIn + kGoalRadiusIn;
        const Spot& a = kGoals[goal_];
        const Spot& b = kGoals[(goal_ + 1) % kGoals.size()];
        const double dx = b.x - a.x, dy = b.y - a.y;
        gx_ = in.x + reach * std::cos(in.h) + dx * std::cos(field_) - dy * std::sin(field_);
        gy_ = in.y + reach * std::sin(in.h) + dx * std::sin(field_) + dy * std::cos(field_);
    }
    void enter(Phase p, const In& in) {
        phase_ = p;
        since_ = frontOk_ = in.t;
        x0_ = in.x;
        y0_ = in.y;
        if (p != Phase::BackUp) {
            hold_ = in.h;
        }
        lastH_ = in.h;
        turned_ = 0.0;
        committed_ = false;
        lined_ = in.t;
        frontRead_ = NAN;
        if (p == Phase::Search) {
            hits_ = 0;
        }
    }
    Out fail(const char* why, const In& in) {
        enter(Phase::Failed, in);
        why_ = why;
        return {};
    }
    Out lost(const In& in) {
        if (++retries_ > 3) {
            return fail("kept losing the tag", in);
        }
        hits_ = 0;
        enter(Phase::Pan, in);  // closer, still looking; Pan itself ends in the full turn
        return {};
    }

    Phase phase_ = Phase::Look;
    const char* why_ = "";
    bool started_ = false;
    std::size_t goal_ = 0;
    int reached_ = 0, hits_ = 0, retries_ = 0;
    double since_ = 0.0, frontOk_ = 0.0, lastSeen_ = -1e9;
    double x0_ = 0.0, y0_ = 0.0, hold_ = 0.0, lastH_ = 0.0, turned_ = 0.0;
    bool committed_ = false;      ///< centred on the tag: driving in on the held heading
    double lined_ = 0.0;          ///< when it was last NOT centred
    double frontRead_ = NAN, frontAt_ = 0.0;  ///< the last believed front reading, and how far along it was
    double tx_ = 0.0, ty_ = 0.0;  ///< the wanted tag, odometry frame
    double gx_ = 0.0, gy_ = 0.0;  ///< where the next goal should be, odometry frame
    double field_ = 0.0;          ///< the odometry heading that is the field's 0
};

}  // namespace shulib::bench::xtags
