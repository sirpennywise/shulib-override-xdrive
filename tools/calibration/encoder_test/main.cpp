// Encoder test — checks that both tracking wheels' sensors are counting.
//
// Spin each wheel by hand and watch the brain screen and the controller:
//   * one full wheel turn should change that wheel's number by about 360
//   * press A on the controller to zero both
// This program never moves a motor.
#include "main.h"

#include <optional>

namespace {
// Each tracking wheel's sensor, the same words as xdrive_config.hpp's .port:
//   a V5 Rotation Sensor's smart port number, or k3WireEncoder (one wheel at most).
constexpr int k3WireEncoder = 21;
constexpr char k3WireTop = 'A', k3WireBottom = 'B';  // the 3-wire encoder's two ports
constexpr int kForwardPort = k3WireEncoder;          // forward-rolling wheel
constexpr int kLateralPort = 18;                     // sideways-rolling wheel
static_assert(kForwardPort != kLateralPort, "the two tracking wheels cannot share one sensor");

std::optional<pros::adi::Encoder> threeWire;  // made in initialize(), only if a wheel uses it
pros::Controller master(pros::E_CONTROLLER_MASTER);

double wheelDeg(int port) {
    return port == k3WireEncoder ? static_cast<double>(threeWire->get_value())
                                 : pros::c::rotation_get_position(static_cast<std::uint8_t>(port)) / 100.0;
}

void zero(int port) {
    if (port == k3WireEncoder) {
        threeWire->reset();
    } else {
        pros::c::rotation_reset_position(static_cast<std::uint8_t>(port));
    }
}
}  // namespace

void initialize() {
    if (kForwardPort == k3WireEncoder || kLateralPort == k3WireEncoder) {
        threeWire.emplace(k3WireTop, k3WireBottom, false);
    }
    zero(kForwardPort);
    zero(kLateralPort);
    pros::screen::print(pros::E_TEXT_MEDIUM, 0, "Encoder test - spin the wheels by hand");
    pros::screen::print(pros::E_TEXT_MEDIUM, 1, "Press A on the controller to zero");
}

void disabled() {}
void competition_initialize() {}
void autonomous() {}

void opcontrol() {
    int tick = 0;
    while (true) {
        if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {
            zero(kForwardPort);
            zero(kLateralPort);
        }
        const double fwd = wheelDeg(kForwardPort);
        const double lat = wheelDeg(kLateralPort);
        pros::screen::print(pros::E_TEXT_MEDIUM, 3, "forward wheel:  %8.1f   (360 = 1 turn)", fwd);
        pros::screen::print(pros::E_TEXT_MEDIUM, 4, "sideways wheel: %8.1f   (360 = 1 turn)", lat);

        // The controller screen is slow: update it every ~150 ms, one line per update.
        if (tick % 3 == 0) {
            master.print(0, 0, "fwd:  %7.1f   ", fwd);
        } else if (tick % 3 == 1) {
            master.print(1, 0, "side: %7.1f   ", lat);
        }
        ++tick;
        pros::delay(50);
    }
}
