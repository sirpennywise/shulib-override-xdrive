#pragma once
//
// drive_tune_math.hpp — the arithmetic of the X-drive's DRIVE TUNER (src/programs/xdrive_tune.hpp,
// 2026-12-14): the straight-line feedforward fit and the score a test move gets. PROS-free, so the
// host suite tests it (test/drive_tune_math_test.cpp).

#include <cmath>
#include <cstddef>

namespace shulib::bench::drivetune {

/// Volts = kS + kV x wheel speed, fitted by least squares over (speed, volts) points, all speeds
/// as magnitudes (one direction's data and the other's pool together).
struct FfFit {
    bool ok = false;
    double kS = 0.0;   ///< volts
    double kV = 0.0;   ///< volts per (in/s) of wheel surface speed
    double r2 = 0.0;   ///< how well the line fits, 0..1
    int points = 0;
};

inline FfFit fitFeedforward(const double* speed, const double* volts, std::size_t n) {
    FfFit f{};
    double sx = 0, sy = 0, sxx = 0, sxy = 0;
    std::size_t m = 0;
    for (std::size_t i = 0; i < n; ++i) {
        if (!std::isfinite(speed[i]) || !std::isfinite(volts[i]) || speed[i] <= 0.5) {
            continue;  // a wheel that barely turned says nothing about kV
        }
        sx += speed[i];
        sy += volts[i];
        sxx += speed[i] * speed[i];
        sxy += speed[i] * volts[i];
        ++m;
    }
    f.points = static_cast<int>(m);
    if (m < 3) {
        return f;
    }
    const double dm = static_cast<double>(m);
    const double den = dm * sxx - sx * sx;
    if (!(std::fabs(den) > 1e-9)) {
        return f;
    }
    f.kV = (dm * sxy - sx * sy) / den;
    f.kS = (sy - f.kV * sx) / dm;
    const double my = sy / dm;
    double ssTot = 0, ssRes = 0;
    for (std::size_t i = 0; i < n; ++i) {
        if (!std::isfinite(speed[i]) || !std::isfinite(volts[i]) || speed[i] <= 0.5) {
            continue;
        }
        const double e = volts[i] - (f.kS + f.kV * speed[i]);
        ssRes += e * e;
        ssTot += (volts[i] - my) * (volts[i] - my);
    }
    f.r2 = ssTot > 0 ? 1.0 - ssRes / ssTot : 0.0;
    f.ok = f.kV > 0.0 && f.kS > -0.5 && f.kS < 4.0 && f.r2 > 0.9;
    return f;
}

/// The wheel speed the fit says `volts` holds.
inline double speedAt(const FfFit& f, double volts) { return f.kV > 0 ? (volts - f.kS) / f.kV : 0.0; }

/// One test move, measured: how long it took to settle, how far it went PAST the target (in the
/// move's own units: degrees for a turn, inches for a drive), and whether it settled at all.
struct MoveResult {
    bool settled = false;
    double seconds = 0.0;
    double overshoot = 0.0;   ///< >= 0
    double finalError = 0.0;  ///< >= 0
};

/// A move's score — LOWER IS BETTER: the settle time, plus a penalty per unit of overshoot and of
/// final error (`unitPenalty` seconds each: 0.05 s per degree for a turn, 0.1 s per inch for a
/// drive), and a flat 10 s for a move that never settled (it timed out or oscillated).
inline double score(const MoveResult& r, double unitPenalty) {
    if (!r.settled) {
        return 10.0 + r.seconds;
    }
    return r.seconds + unitPenalty * (r.overshoot + r.finalError);
}

}  // namespace shulib::bench::drivetune
