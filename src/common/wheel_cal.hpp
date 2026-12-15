#pragma once
//
// wheel_cal.hpp — the arithmetic of the X-drive's tracking-wheel calibration (2026-12-14).
//
// The robot drives (or strafes) about 48 in while a distance sensor watches a wall. The sensor's
// change is the TRUE travel; the odometry's change, computed with the wheel diameter in
// src/robots/xdrive_config.hpp, is the MEASURED travel. If the odometry under-reads, the configured
// diameter is too small:
//
//     new diameter = configured diameter x (sum of true travel) / (sum of odometry travel)
//
// Summing over several runs (forward AND back, left AND right) averages out sensor noise and any
// difference between the two directions. PROS-free so the host suite tests it
// (test/wheel_cal_test.cpp); the driving and the screen are src/programs/xdrive_wheel_cal.hpp.

#include <cmath>
#include <cstddef>

namespace shulib::bench::wheelcal {

/// Which tracking wheel a run calibrates: Forward = the vertical wheel (robot drives forward or
/// back), Lateral = the horizontal wheel (robot strafes left or right).
enum class Axis { Forward, Lateral };

/// The robot's travel along `axis` (body frame AT THE START: +forward, +left), from the change in
/// its field position (dx, dy) and its heading at the start, in radians CCW.
inline double bodyTravel(Axis axis, double dx, double dy, double startHeadingRad) {
    const double c = std::cos(startHeadingRad);
    const double s = std::sin(startHeadingRad);
    return axis == Axis::Forward ? dx * c + dy * s : -dx * s + dy * c;
}

/// Where a distance sensor faces. A sensor's reading GROWS as the robot moves away from the wall
/// it faces: the BACK sensor grows driving forward, the FRONT shrinks; strafing left (+Y) the
/// RIGHT sensor grows and the LEFT shrinks.
enum class Facing { Front, Back, Left, Right };

/// The axis a sensor measures.
constexpr Axis axisOf(Facing f) { return f == Facing::Front || f == Facing::Back ? Axis::Forward : Axis::Lateral; }

/// +1 when the reading grows as the robot moves along +axis (forward / left), -1 when it shrinks.
constexpr double growSign(Facing f) { return f == Facing::Back || f == Facing::Right ? 1.0 : -1.0; }

/// The robot's travel along +axis as this sensor sees it, from two readings.
constexpr double sensorTravel(Facing f, double startIn, double endIn) { return growSign(f) * (endIn - startIn); }

/// A distance reading is usable for calibration: a return (confidence), and inside the V5 distance
/// sensor's range (2000 mm = 78.7 in; past ~75 in the readings get unreliable).
constexpr double kMaxUsableIn = 75.0;
constexpr double kMinConfidence = 0.4;
constexpr bool usable(double distanceIn, double confidence) {
    return distanceIn > 0.3 && distanceIn < kMaxUsableIn && confidence >= kMinConfidence;
}

/// One wheel's running total over the runs so far.
struct Tally {
    int runs = 0;
    double sumTrue = 0.0;    ///< inches, true travel (distance sensors), all runs
    double sumOdom = 0.0;    ///< inches, odometry travel, all runs
    double minRatio = 0.0;   ///< smallest true/odom of one run
    double maxRatio = 0.0;   ///< largest true/odom of one run

    /// Add one run. Both travels are in the run's direction and must be positive and at least
    /// 6 in (a run that barely moved says nothing); returns false (and adds nothing) otherwise.
    bool add(double trueIn, double odomIn) {
        if (!(trueIn >= 6.0) || !(odomIn >= 6.0) || !std::isfinite(trueIn) || !std::isfinite(odomIn)) {
            return false;
        }
        const double r = trueIn / odomIn;
        minRatio = runs == 0 ? r : (r < minRatio ? r : minRatio);
        maxRatio = runs == 0 ? r : (r > maxRatio ? r : maxRatio);
        sumTrue += trueIn;
        sumOdom += odomIn;
        ++runs;
        return true;
    }

    /// true / odometry over every run (1.0 with no runs).
    [[nodiscard]] double ratio() const { return runs > 0 ? sumTrue / sumOdom : 1.0; }

    /// The diameter to put in xdrive_config.hpp, given the one the odometry used.
    [[nodiscard]] double suggestedDiameter(double configuredIn) const { return configuredIn * ratio(); }

    /// Half the spread between the runs, as a percentage (how much to trust the answer).
    [[nodiscard]] double spreadPercent() const { return runs > 1 ? (maxRatio - minRatio) * 50.0 : 0.0; }
};

}  // namespace shulib::bench::wheelcal
