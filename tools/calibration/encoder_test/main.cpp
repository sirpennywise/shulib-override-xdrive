// Encoder test — checks the 3-wire Optical Shaft Encoder (forward tracking wheel) on ports A/B
// and the V5 Rotation sensor (sideways tracking wheel) on port 18.
//
// Spin each wheel by hand and watch the brain screen and the controller:
//   * one full wheel turn should change "enc" by about 360 and "rot" by about 360.0
//   * press A on the controller to zero both readings
// This program never moves a motor.
#include "main.h"

namespace {
pros::adi::Encoder enc('A', 'B', false);  // 3-wire encoder: cables in A and B
pros::Rotation rot(18);                   // V5 Rotation sensor on smart port 18
pros::Controller master(pros::E_CONTROLLER_MASTER);
}  // namespace

void initialize() {
    pros::screen::print(pros::E_TEXT_MEDIUM, 0, "Encoder test - spin the wheels by hand");
    pros::screen::print(pros::E_TEXT_MEDIUM, 1, "Press A on the controller to zero");
    rot.reset_position();
    enc.reset();
}

void disabled() {}
void competition_initialize() {}
void autonomous() {}

void opcontrol() {
    int tick = 0;
    while (true) {
        if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {
            enc.reset();
            rot.reset_position();
        }

        const long encTicks = static_cast<long>(enc.get_value());
        const double rotDeg = rot.get_position() / 100.0;  // centidegrees -> degrees

        pros::screen::print(pros::E_TEXT_MEDIUM, 3, "enc (A/B):   %6ld   (360 = 1 turn)", encTicks);
        pros::screen::print(pros::E_TEXT_MEDIUM, 4, "rot (port 18): %8.1f deg", rotDeg);

        // The controller screen is slow: update it every ~150 ms, one line per update.
        if (tick % 3 == 0) {
            master.print(0, 0, "enc: %6ld      ", encTicks);
        } else if (tick % 3 == 1) {
            master.print(1, 0, "rot: %7.1f    ", rotDeg);
        }
        ++tick;
        pros::delay(50);
    }
}
