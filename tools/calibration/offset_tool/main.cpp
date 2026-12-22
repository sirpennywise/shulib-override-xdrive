// Tracking Wheel Offset Tool — measures the two tracking-wheel offsets for shulib's
// src/robots/xdrive_config.hpp by spinning the robot in place and comparing each wheel's travel
// with the IMU's measured angle.
//
// THE MATH (same sign conventions as shulib's PilonsOdometry; CCW angle positive):
//   pure spin -> the tracking centre does not move, so
//     forward wheel offset (+LEFT of centre)    = -(forward wheel travel) / angle
//     lateral wheel offset (+FORWARD of centre) =  (lateral wheel travel) / angle
// Spinning both ways and averaging cancels most IMU drift and wheel slip.
//
// CONTROLS:  A = start a measurement    B (or touching any stick) = stop immediately
//
// HARDWARE (RobotPortsList.txt): drive FL 12, BL 11, BR 10, FR 9 (signs as shulib's config, so a
// positive voltage on every motor spins the robot COUNTER-CLOCKWISE); IMU 5. Each
// tracking wheel is a V5 Rotation Sensor or the red 3-wire encoder: choose below. 2.75 in wheels.
#include "main.h"

#include <cmath>
#include <cstdio>
#include <optional>

namespace {

// ---- Robot settings (keep in step with shulib's xdrive_config.hpp / adi_pod.hpp) ----
// EFFECTIVE diameters from the push test (keep in step with shulib xdrive_config.hpp)
constexpr double kForwardWheelDiameterIn = 2.8086;  // wheel cal 2026-12-20
constexpr double kLateralWheelDiameterIn = 2.8339;  // wheel cal 2026-12-20

// Each tracking wheel's sensor, the same words as xdrive_config.hpp's .port and .reversed:
//   a V5 Rotation Sensor's smart port number, or k3WireEncoder (one wheel at most).
constexpr int k3WireEncoder = 21;
constexpr char k3WireTop = 'A', k3WireBottom = 'B';  // the 3-wire encoder's two ports
constexpr int kForwardPort = k3WireEncoder;          // forward-rolling wheel
constexpr bool kForwardReversed = true;
constexpr int kLateralPort = 18;                     // sideways-rolling wheel
constexpr bool kLateralReversed = false;
static_assert(kForwardPort != kLateralPort, "the two tracking wheels cannot share one sensor");

constexpr double kTurnsPerDirection = 5.0;   // full turns each way
constexpr int kSpinMillivolts = 3500;        // slow, so the wheels do not slip (max 12000)
constexpr int kRampMs = 600;                 // gentle speed-up / slow-down
constexpr int kTimeoutMsPerDirection = 40000;

constexpr double kPi = 3.14159265358979323846;
constexpr double kForwardWheelRadiusIn = kForwardWheelDiameterIn / 2.0;
constexpr double kLateralWheelRadiusIn = kLateralWheelDiameterIn / 2.0;

pros::MotorGroup drive({-12, -11, -10, -9});      // FL, BL, BR, FR — all + = spin CCW
pros::Imu imu(5);
std::optional<pros::adi::Encoder> threeWire;      // made in initialize(), only if a wheel uses it
pros::Controller master(pros::E_CONTROLLER_MASTER);

struct SpinResult {
    bool ok = false;
    double angleRad = 0.0;       // CCW positive
    double forwardTravelIn = 0.0;
    double lateralTravelIn = 0.0;
};

// ---- Readings in shulib's units ----
double headingCcwRad() { return -imu.get_rotation() * kPi / 180.0; }  // IMU is CW-positive
double wheelDeg(int port, bool reversed) {
    const double deg = port == k3WireEncoder ? static_cast<double>(threeWire->get_value())
                                             : pros::c::rotation_get_position(static_cast<std::uint8_t>(port)) / 100.0;
    return reversed ? -deg : deg;
}
double forwardTravelIn() {
    return wheelDeg(kForwardPort, kForwardReversed) * kPi / 180.0 * kForwardWheelRadiusIn;
}
double lateralTravelIn() {
    return wheelDeg(kLateralPort, kLateralReversed) * kPi / 180.0 * kLateralWheelRadiusIn;
}
void startWheel(int port) {
    if (port == k3WireEncoder) {
        threeWire.emplace(k3WireTop, k3WireBottom, false);
        threeWire->reset();
    } else {
        pros::c::rotation_set_reversed(static_cast<std::uint8_t>(port), false);
        pros::c::rotation_reset_position(static_cast<std::uint8_t>(port));
    }
}

// ---- Screen helpers ----
void screenLine(int line, const char* text) {
    pros::screen::erase_line(0, line * 20, 480, line * 20 + 19);
    pros::screen::print(pros::E_TEXT_MEDIUM, line, "%s", text);
}

void controllerLines(const char* l0, const char* l1, const char* l2) {
    master.clear();
    pros::delay(60);
    master.print(0, 0, "%s", l0);
    pros::delay(60);
    master.print(1, 0, "%s", l1);
    pros::delay(60);
    master.print(2, 0, "%s", l2);
    pros::delay(60);
}

bool abortRequested() {
    if (master.get_digital(pros::E_CONTROLLER_DIGITAL_B)) return true;
    const int sticks[4] = {master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_X),
                           master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y),
                           master.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X),
                           master.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_Y)};
    for (int s : sticks) {
        if (std::abs(s) > 30) return true;
    }
    return false;
}

void stopDrive() {
    drive.move_voltage(0);
    drive.brake();
}

// One spin: direction +1 = counter-clockwise, -1 = clockwise.
SpinResult spin(int direction) {
    SpinResult r;
    stopDrive();
    pros::delay(400);  // settle before zeroing

    const double startHeading = headingCcwRad();
    const double startFwd = forwardTravelIn();
    const double startLat = lateralTravelIn();
    const double targetRad = kTurnsPerDirection * 2.0 * kPi;

    const std::uint32_t t0 = pros::millis();
    char buf[64];
    while (true) {
        if (abortRequested()) {
            stopDrive();
            return r;  // ok = false
        }
        const std::uint32_t elapsed = pros::millis() - t0;
        if (elapsed > static_cast<std::uint32_t>(kTimeoutMsPerDirection)) {
            stopDrive();
            screenLine(9, "TIMED OUT - is the robot stuck? Is the IMU on port 5?");
            return r;
        }
        const double turned = std::abs(headingCcwRad() - startHeading);
        const double remaining = targetRad - turned;
        if (remaining <= 0.0) break;

        // ramp up at the start, ramp down over the last ~quarter turn
        double scale = std::min(1.0, static_cast<double>(elapsed) / kRampMs);
        scale = std::min(scale, std::max(0.35, remaining / (0.5 * kPi)));
        drive.move_voltage(static_cast<int>(direction * kSpinMillivolts * scale));

        std::snprintf(buf, sizeof buf, "Spinning %s: %5.0f of %4.0f deg",
                      direction > 0 ? "CCW" : "CW ", turned * 180.0 / kPi,
                      targetRad * 180.0 / kPi);
        screenLine(4, buf);
        pros::delay(10);
    }

    stopDrive();
    pros::delay(800);  // let the robot fully stop before the final reading

    r.angleRad = headingCcwRad() - startHeading;
    r.forwardTravelIn = forwardTravelIn() - startFwd;
    r.lateralTravelIn = lateralTravelIn() - startLat;
    r.ok = std::abs(r.angleRad) > kPi;  // at least half a turn really happened
    return r;
}

void saveToSd(double fwdOff, double latOff, double fwdSpread, double latSpread) {
    if (!pros::usd::is_installed()) return;
    FILE* f = std::fopen("/usd/tracking_offsets.txt", "a");
    if (f == nullptr) return;
    std::fprintf(f,
                 "forward offset %.3f in (+LEFT)   spread %.3f\n"
                 "lateral offset %.3f in (+FORWARD) spread %.3f\n"
                 "  .forward ... .offset = units::Length{%.2f}\n"
                 "  .lateral ... .offset = units::Length{%.2f}\n\n",
                 fwdOff, fwdSpread, latOff, latSpread, fwdOff, latOff);
    std::fclose(f);
}

void runMeasurement() {
    char buf[80];
    pros::screen::erase();
    screenLine(0, "Tracking Wheel Offset Tool - MEASURING");
    screenLine(1, "B or any stick = STOP");
    controllerLines("Measuring...", "B = STOP", "");

    const SpinResult ccw = spin(+1);
    if (!ccw.ok) {
        screenLine(6, "Stopped - CCW spin did not finish. Press A to retry.");
        controllerLines("STOPPED", "A = retry", "");
        return;
    }
    const SpinResult cw = spin(-1);
    if (!cw.ok) {
        screenLine(6, "Stopped - CW spin did not finish. Press A to retry.");
        controllerLines("STOPPED", "A = retry", "");
        return;
    }

    // Offsets from each direction, then the average.
    const double fwdCcw = -ccw.forwardTravelIn / ccw.angleRad;
    const double fwdCw = -cw.forwardTravelIn / cw.angleRad;
    const double latCcw = ccw.lateralTravelIn / ccw.angleRad;
    const double latCw = cw.lateralTravelIn / cw.angleRad;
    const double fwdOff = 0.5 * (fwdCcw + fwdCw);
    const double latOff = 0.5 * (latCcw + latCw);
    const double fwdSpread = std::abs(fwdCcw - fwdCw);
    const double latSpread = std::abs(latCcw - latCw);

    pros::screen::erase();
    screenLine(0, "RESULT - put these in src/robots/xdrive_config.hpp");
    std::snprintf(buf, sizeof buf, "Forward wheel : offset = %.2f in", fwdOff);
    screenLine(2, buf);
    std::snprintf(buf, sizeof buf, "   (+ = LEFT of centre)  CCW %.2f / CW %.2f", fwdCcw, fwdCw);
    screenLine(3, buf);
    std::snprintf(buf, sizeof buf, "Lateral wheel : offset = %.2f in", latOff);
    screenLine(5, buf);
    std::snprintf(buf, sizeof buf, "   (+ = FORWARD of centre) CCW %.2f / CW %.2f", latCcw, latCw);
    screenLine(6, buf);
    std::snprintf(buf, sizeof buf, "IMU turned: CCW %.0f deg, CW %.0f deg",
                  ccw.angleRad * 180.0 / kPi, cw.angleRad * 180.0 / kPi);
    screenLine(8, buf);
    // A wheel that rolled (almost) nothing over 10 turns is not touching the tiles or not
    // plugged in - its "offset" would be a false 0, so say so instead of reporting it.
    constexpr double kDeadTravelIn = 0.05;
    const bool fwdDead = std::abs(ccw.forwardTravelIn) < kDeadTravelIn
                         && std::abs(cw.forwardTravelIn) < kDeadTravelIn;
    const bool latDead = std::abs(ccw.lateralTravelIn) < kDeadTravelIn
                         && std::abs(cw.lateralTravelIn) < kDeadTravelIn;
    if (fwdDead) screenLine(3, "   NO READING: forward wheel never turned - on the tiles? plugged in?");
    if (latDead) screenLine(6, "   NO READING: lateral wheel never turned - on the tiles? plugged in?");

    const bool consistent = fwdSpread < 0.25 && latSpread < 0.25;
    if (fwdDead || latDead) {
        screenLine(9, "A wheel did not turn - fix it, then A = measure again");
    } else {
        screenLine(9, consistent ? "Directions agree (good). A = measure again"
                                 : "Directions DISAGREE >0.25 in - wheel slip? Try again (A)");
    }
    if (pros::usd::is_installed() && !fwdDead && !latDead) {
        saveToSd(fwdOff, latOff, fwdSpread, latSpread);
        screenLine(10, "Saved to SD card: tracking_offsets.txt");
    }

    screenLine(11, "X = back to live wheel readings");

    char l0[20], l1[20];
    if (fwdDead) {
        std::snprintf(l0, sizeof l0, "Fwd: NO READING");
    } else {
        std::snprintf(l0, sizeof l0, "Fwd: %.2f in", fwdOff);
    }
    if (latDead) {
        std::snprintf(l1, sizeof l1, "Lat: NO READING");
    } else {
        std::snprintf(l1, sizeof l1, "Lat: %.2f in", latOff);
    }
    controllerLines(l0, l1, (consistent && !fwdDead && !latDead) ? "OK  A=again" : "CHECK A=again");

    std::printf("forward offset %.3f (ccw %.3f cw %.3f)  lateral offset %.3f (ccw %.3f cw %.3f)\n",
                fwdOff, fwdCcw, fwdCw, latOff, latCcw, latCw);
}

void showIdle() {
    pros::screen::erase();
    screenLine(0, "Tracking Wheel Offset Tool");
    screenLine(2, "1. Put the robot on flat field tiles, clear space");
    screenLine(3, "   around it (it spins 5 turns each way).");
    screenLine(4, "2. Press A on the controller to start.");
    screenLine(5, "3. B or touching any stick stops it at once.");
    screenLine(7, "Check first: push the robot by hand ON THE TILES -");
    screenLine(8, "both wheel numbers below must change.");
    controllerLines("Offset tool", "A = start", "B = stop");
}

// Live sensor readings on the idle screen, so a wheel that is off the tiles or unplugged is
// obvious BEFORE a measurement.
void showLive() {
    char buf[80];
    std::snprintf(buf, sizeof buf, "Forward wheel : %7.2f in", forwardTravelIn());
    screenLine(10, buf);
    std::snprintf(buf, sizeof buf, "Lateral wheel : %7.2f in", lateralTravelIn());
    screenLine(11, buf);
    std::snprintf(buf, sizeof buf, "IMU heading:             %7.1f deg (CCW +)",
                  headingCcwRad() * 180.0 / kPi);
    screenLine(12, buf);
}

}  // namespace

void initialize() {
    pros::screen::erase();
    screenLine(0, "Calibrating IMU - do not move the robot...");
    imu.reset(true);  // blocks ~2-3 s
    startWheel(kForwardPort);
    startWheel(kLateralPort);
    drive.set_brake_mode_all(pros::E_MOTOR_BRAKE_BRAKE);
}

void disabled() { stopDrive(); }
void competition_initialize() {}
void autonomous() {}

void opcontrol() {
    showIdle();
    bool showingResult = false;
    int tick = 0;
    while (true) {
        if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {
            runMeasurement();
            showingResult = true;
        }
        // Live readings while idle; after a measurement, keep the result on screen
        // (X returns to the live screen).
        if (showingResult && master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_X)) {
            showingResult = false;
            showIdle();
        }
        if (!showingResult && tick % 5 == 0) showLive();
        ++tick;
        pros::delay(20);
    }
}
