#pragma once
//
// adi_pod.hpp — where the 3-wire Optical Shaft Encoder tracking wheel lives (PROS-free, so the
// robot configs and host tests can include it).
//
// shulib's config only knows tracking wheels by SMART port (1..21). The red 3-wire encoder has no
// smart port, so one smart port number is RESERVED as a stand-in: when the robot asks the device
// provider for a rotation sensor on kAdiPodStandInPort, it gets the ADI encoder on
// kAdiPodTopPort/kAdiPodBottomPort instead (hal/pros/device_provider.hpp, rotation()).
//
// NOTHING may be plugged into the stand-in smart port, and no other config field may use it.

#include <cstdint>

namespace shulib::hal {

/// Smart port number that stands for the ADI encoder in a RobotConfig. Must be otherwise unused.
inline constexpr std::uint8_t kAdiPodStandInPort = 21;

/// The encoder's two 3-wire ports ('A'..'H'); must be an adjacent pair (A/B, C/D, E/F, G/H).
inline constexpr std::uint8_t kAdiPodTopPort = 'A';
inline constexpr std::uint8_t kAdiPodBottomPort = 'B';

/// Flip if the wheel counts the wrong way (push the robot LEFT by hand: the lateral reading
/// should go UP; forward-rolling wheel: push FORWARD, reading should go UP).
inline constexpr bool kAdiPodReversed = true;  // 2026-12-20: forward wheel on the new frame counted backwards

}  // namespace shulib::hal
