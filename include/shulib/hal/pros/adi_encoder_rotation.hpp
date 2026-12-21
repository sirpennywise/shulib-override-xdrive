#pragma once
//
// AdiEncoderRotation — the red 3-wire VEX Optical Shaft Encoder behind hal::IRotation, so it can
// be a tracking wheel exactly like a V5 Rotation sensor (ProsRotation). PROS reports the encoder
// in ticks, 360 per shaft revolution, i.e. degrees; this converts to radians once.
// Like ProsRotation, a PROS_ERR read holds the last good value and counts a fault.

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wshadow"
#pragma GCC diagnostic ignored "-Wsign-conversion"
#include "pros/adi.hpp"
#include "pros/error.h"
#include "pros/rtos.hpp"
#pragma GCC diagnostic pop

#include <cstdint>

#include "shulib/hal/rotation.hpp"
#include "shulib/math/angle.hpp"
#include "shulib/units/quantity.hpp"

namespace shulib::hal::pros {

class AdiEncoderRotation final : public IRotation {
public:
    /// `top`/`bottom` are 3-wire ports 'A'..'H' (an adjacent pair).
    AdiEncoderRotation(std::uint8_t top, std::uint8_t bottom, bool reversed = false)
        : enc_{top, bottom, reversed} {
        // The first read after init can be garbage (seen 2026-12-20: a -8.6e6 in jump at t=0.37,
        // ODO_STUCK on every boot). Let the 3-wire port finish configuring, then zero it.
        // shortcut: a fixed 50 ms wait, upgrade to polling for a sane value if 50 ms ever isn't enough.
        ::pros::delay(50);
        enc_.reset();
    }

    [[nodiscard]] units::AngleDim position() const override {
        const std::int32_t ticks = enc_.get_value();
        if (ticks == PROS_ERR) {
            faultedReads_ += 1;
            return lastPosition_;
        }
        lastPosition_ = units::AngleDim{static_cast<double>(ticks) * kDegToRad};
        return lastPosition_;
    }

    /// The ADI encoder has no velocity reading: differentiate position between calls.
    [[nodiscard]] units::AngularVelocity velocity() const override {
        const std::uint32_t now = ::pros::millis();
        const double pos = position().value();
        if (lastVelTimeMs_ != 0 && now > lastVelTimeMs_) {
            lastVelocity_ = units::AngularVelocity{(pos - lastVelPos_) * 1000.0
                                                   / static_cast<double>(now - lastVelTimeMs_)};
        }
        lastVelTimeMs_ = now;
        lastVelPos_ = pos;
        return lastVelocity_;
    }

    [[nodiscard]] int faultedReads() const noexcept { return faultedReads_; }

private:
    static constexpr double kDegToRad = math::Angle::kPi / 180.0;

    ::pros::adi::Encoder enc_;
    mutable units::AngleDim lastPosition_{0.0};
    mutable units::AngularVelocity lastVelocity_{0.0};
    mutable double lastVelPos_ = 0.0;
    mutable std::uint32_t lastVelTimeMs_ = 0;
    mutable int faultedReads_ = 0;
};

}  // namespace shulib::hal::pros
