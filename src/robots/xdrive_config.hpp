#pragma once
//
// xdrive_config.hpp — THE INVENTED X-DRIVE, AS DATA (G1 Part 2c, 2026-09-26).
//
// ═══ READ THIS FIRST: NO ROBOT HAS THESE PORTS ══════════════════════════════════════
// Every number below is INVENTED (A4 register HA-111). No X-drive robot has been measured; the
// ports, the motor signs, the cartridge (HA-15), the drive radius (HA-17), the tracking-wheel
// sizes and offsets (HA-12, HA-13) and the GPS lever arm (HA-10) are stand-ins from the day the
// whole object graph first booted (2026-08-12). The build that uses them — `make ROBOT=xdrive`,
// src/programs/xdrive_program.cpp — CANNOT boot on a real robot: on robot two the provider refuses port 1
// (the radio) before anything is opened, and the program says so on its screen and on serial.
// Robot two's ports come from the calibration record on its SD card (src/common/boot_source.{hpp,cpp})
// and are never typed here.
//
// ═══ WHAT CHANGED AT G1 PART 2c ═════════════════════════════════════════════════════
// Until Part 2c this robot was a hand-wired object graph in src/main.cpp: port constants, a
// `struct Robot` holding four ProsMotors, a ProsImu, a ProsGps, two ProsRotations, the Pilons
// odometry, the localizer, the context, the motion deps and the Chassis, built by a function-local
// static on first use. It is now ONE config::RobotConfig, built by robot::Robot over
// hal::pros::ProsDeviceProvider — exactly the way "shulib Drive" builds robot two, and the way a
// student's program will build theirs. The numbers are main.cpp's, unchanged:
// test/xdrive_config_test.cpp pins every field against a transcription of the old constants, and
// the session header's port map against the text main.cpp's portMapString() printed.
//
// ONE DIFFERENCE IN THE GRAPH, stated so it is a decision and not a surprise: robot::Robot
// installs a GPS CORRECTOR whenever a config says a GPS is present (robot.hpp, "ABSENT IS NOT
// NULL"; test/robot_builder_test.cpp case 6b pins that graph bit for bit against a hand-wired one
// with the corrector). main.cpp's graph put the ProsGps in the context and gave the localizer NO
// corrector. The config says what this robot carries — HA-111's map defines a GPS on port 9 — and
// the builder decides what that means; the alternative (declaring the GPS absent to keep the old
// corrector-less graph) would drop the GPS from the port map and the context, and would describe a
// different robot. Neither graph has booted on a robot over real adapters either way (the one
// X-drive boot on record, 2026-08-12, was the old graph over FAKE devices).
//
// ═══ constexpr ══════════════════════════════════════════════════════════════════════
// `inline constexpr`, the form robot_config.hpp's header promises for a hand-typed or generated
// config: every field is a literal type with a constexpr default, so the compiler checks the whole
// value at compile time. This is the tree's FIRST constexpr RobotConfig instance, and
// test/xdrive_config_test.cpp proves it is one with static_asserts that read it.
//
// PROS-free, so the host test includes it from src/ (`robots/xdrive_config.hpp`), as it does the
// chassis table.

#include <cstdint>

#include "shulib/config/robot_config.hpp"
#include "shulib/hal/adi_pod.hpp"
#include "shulib/hal/drivetrain_description.hpp"
#include "shulib/units/quantity.hpp"

namespace shulib::bench {

/// The invented X-drive (A4 register HA-111): four GREEN wheel motors FL 1, BL 2, BR -3, FR -4 in
/// x_drive.hpp's canonical wheel order (the signs INVENTED with the rest), the IMU on 10, a 7.0 in
/// drive radius, two 2.0 in tracking wheels on rotation sensors 5 (forward, offset -3.0 in LEFT) and
/// 6 (lateral, offset -4.5 in FORWARD), and a GPS on 9 with a zero lever arm. Tuning: the library's
/// PROVISIONAL defaults, as main.cpp's `Chassis{deps, pacer}` had them. The identity's name carries
/// the HA-111 label, because `config::XDriveDrivetrain` has no provenance field and the banner
/// (`robot::Robot::describe()`) must say what this robot is.
// ═══ OUR ROBOT (2026-12-02) ═════════════════════════════════════════════════════════
// PORTS are from RobotPortsList.txt (real). All geometry is now MEASURED (2026-12-02): motor
// signs (drive test), green cartridges, 8.8 in drive radius, 2.75 in tracking wheels, offsets
// from the IMU spin offset tool. Motion tuning (feedforward, PID, limits) MEASURED 2026-12-14 (.tuning below).
// PORTS re-read from RobotPortsList.txt 2026-12-20 (new frame): the tracking wheels SWAPPED sensors.
// The VERTICAL (forward) tracking wheel is the 3-wire Optical Shaft Encoder on A/B; shulib reaches it
// through the reserved stand-in smart port hal::kAdiPodStandInPort (21) — see hal/adi_pod.hpp.
// Nothing may be plugged into smart port 21.
// No GPS on this robot. The FRONT (2) and BACK (4) distance sensors are not declared: shulib's
// wall reset only has LEFT/RIGHT slots.

// ═══ CHOOSE EACH TRACKING WHEEL'S SENSOR (its `.port` below) ════════════════════════
//   V5 Rotation Sensor      .port = 18              its smart port number
//   red 3-wire encoder      .port = k3WireEncoder   its 3-wire ports: shulib/hal/adi_pod.hpp (A/B);
//                                                   one wheel at most; keep smart port 21 empty
// `.reversed`: push the robot by hand. Forward must make X go UP, left must make Y go UP. If one goes
// down, change that wheel's .reversed. It works the same for both kinds of sensor.
inline constexpr std::uint8_t k3WireEncoder = hal::kAdiPodStandInPort;

inline constexpr config::RobotConfig kInventedXDrive{
    .identity = {.name = "Our X-drive"},
    .drivetrain = {.kind = config::DrivetrainKind::XDrive,
                   // FL 12, BL 11, BR 10, FR 9 (x_drive.hpp's wheel order). Signs: + = the
                   // wheel pushes the robot counter-clockwise (x_drive.hpp's convention).
                   .xdrive = {.ports = {-12, -11, -10, -9},  // signs from drive test 2026-12-02 (old frame); drive and strafe checked by hand 2026-12-20
                              .cartridge = hal::MotorCartridge::Green,  // confirmed 2026-12-02: green (200 rpm)
                              .imuPort = 5,
                              .driveRadius = units::Length{5.2}}},  // new frame 2026-12-20: drive tuner spins (R)
    .odometry = {.kind = config::OdometryKind::TrackingWheels,
                 // Vertical (forward-rolling) wheel: Optical Shaft Encoder on A/B.
                 .wheels = {.forward = {.port = k3WireEncoder,
                                        // 2.75 in wheel; EFFECTIVE diameter from the wheel
                                        // calibration (X in the X-drive program, 2026-12-14)
                                        .wheelDiameter = units::Length{2.8086},  // new frame 2026-12-20: wheel cal, 4 runs +-0.7%
                                        // offset tool 2026-12-20 (new frame): CCW -0.43 / CW -0.48
                                        .offset = units::Length{-0.45},  // +LEFT
                                        .reversed = true},  // counted backwards, 2026-12-20
                            // Horizontal (sideways-rolling) wheel: V5 Rotation sensor on port 18.
                            .lateral = {.port = 18,
                                        // 2.75 in wheel; EFFECTIVE diameter from the wheel
                                        // calibration (X in the X-drive program, 2026-12-14)
                                        .wheelDiameter = units::Length{2.8339},  // new frame 2026-12-20: wheel cal, 2 runs +-0.2%
                                        // offset tool 2026-12-20 (new frame): CCW -1.11 / CW -1.14
                                        .offset = units::Length{-1.12},  // +FORWARD
                                        .reversed = false}}},
    .sensors = {.gps = {.present = false},
                .walls = {.left = {.port = 1}, .right = {.port = 3}}},  // mounts UNSET until measured
    // MOTION TUNING — measured 2026-12-14 with the DRIVE TUNER (UP in the X-drive program,
    // src/programs/xdrive_tune.hpp). Every other motion number is still the library's default.
    .tuning = {.motion = {
                   // DRIVE TUNER on the new frame, 2026-12-20.
                   // Feedforward: volts = 0.63 + 0.3326 x wheel speed (in/s), from the FEEDFORWARD test.
                   .wheelFf = {.kS = 0.63, .kV = 0.3326, .kA = 0.0},
                   .translation = {.kP = 4.5, .kD = 0.0},  // DRIVE PID test, re-run 2026-12-20 at the 5.2 in radius
                   .heading = {.kP = 6.0, .kD = 0.0},  // TURN PID test, re-run at the 5.1 in radius (kD 0 / 0.05 across two runs)
                   // Limits: top wheel speed 31.2 in/s; forward = 31.2 x sqrt(2);
                   // turning = 31.2 / 5.2 in drive radius.
                   .maxLinearSpeed = units::Velocity{44.1},
                   .maxAngularSpeed = units::AngularVelocity{6.0},
                   .maxWheelSpeed = units::Velocity{31.2}}},
};

}  // namespace shulib::bench
