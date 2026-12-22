// 3-Wire Port Check — finds out whether the Optical Shaft Encoder (or any 3-wire sensor) is alive
// and which ports it is really plugged into. It never moves a motor.
//
// MODE 1 (start): RAW PORTS. Every 3-wire port A..H is read as an on/off input about 1000 times a
//   second. For each port the screen shows its current state (0/1) and how many times it has
//   CHANGED. Spin the encoder's wheel slowly by hand:
//     * a working encoder makes TWO ports change (its two cables), counting up together;
//     * only ONE port changing  -> the other cable is damaged, backwards or loose;
//     * NO port changing        -> the encoder/cable is faulty, or the shaft is not turning it.
// MODE 2: ENCODERS. Reads all four legal pairs (A/B, C/D, E/F, G/H) as encoders at once, so you
//   see the count for wherever the encoder is plugged. One wheel turn should be about 360.
//
// CONTROLS: A = switch mode    X = zero the counts
#include "main.h"

#include <array>
#include <cstdio>
#include <cstring>
#include <memory>

namespace {

constexpr std::array<char, 8> kPorts = {'A', 'B', 'C', 'D', 'E', 'F', 'G', 'H'};

pros::Controller master(pros::E_CONTROLLER_MASTER);

// ---- Mode 1: raw digital inputs, sampled fast in their own task ----
std::array<std::unique_ptr<pros::adi::DigitalIn>, 8> inputs;
std::array<int, 8> lastState{};
std::array<long, 8> changes{};
volatile bool rawMode = true;
pros::Mutex dataLock;

// ---- Mode 2: four encoders on the four legal pairs ----
std::array<std::unique_ptr<pros::adi::Encoder>, 4> encoders;

void startRaw() {
    for (auto& e : encoders) e.reset();
    for (std::size_t i = 0; i < kPorts.size(); ++i) {
        inputs[i] = std::make_unique<pros::adi::DigitalIn>(kPorts[i]);
        lastState[i] = inputs[i]->get_value();
        changes[i] = 0;
    }
}

void startEncoders() {
    for (auto& in : inputs) in.reset();
    for (std::size_t p = 0; p < encoders.size(); ++p) {
        encoders[p] = std::make_unique<pros::adi::Encoder>(kPorts[2 * p], kPorts[2 * p + 1], false);
        encoders[p]->reset();
    }
}

void sampler(void*) {
    while (true) {
        if (rawMode) {
            dataLock.take();
            for (std::size_t i = 0; i < kPorts.size(); ++i) {
                if (!inputs[i]) continue;
                const int v = inputs[i]->get_value();
                if (v != lastState[i]) {
                    ++changes[i];
                    lastState[i] = v;
                }
            }
            dataLock.give();
        }
        pros::delay(1);
    }
}

void line(int n, const char* text) {
    pros::screen::erase_line(0, n * 20, 480, n * 20 + 19);
    pros::screen::print(pros::E_TEXT_MEDIUM, n, "%s", text);
}

void drawHeader() {
    pros::screen::erase();
    line(0, rawMode ? "3-Wire Port Check - RAW PORTS (A = encoder mode)"
                    : "3-Wire Port Check - ENCODERS (A = raw port mode)");
    line(1, "Spin the encoder wheel SLOWLY by hand.   X = zero counts");
}

void drawRaw() {
    std::array<int, 8> state{};
    std::array<long, 8> count{};
    dataLock.take();
    state = lastState;
    count = changes;
    dataLock.give();

    char buf[96];
    line(3, "Port:     A     B     C     D     E     F     G     H");
    std::snprintf(buf, sizeof buf, "State:    %d     %d     %d     %d     %d     %d     %d     %d",
                  state[0], state[1], state[2], state[3], state[4], state[5], state[6], state[7]);
    line(4, buf);
    std::snprintf(buf, sizeof buf, "Changes:%5ld %5ld %5ld %5ld %5ld %5ld %5ld %5ld", count[0],
                  count[1], count[2], count[3], count[4], count[5], count[6], count[7]);
    line(5, buf);

    // Plain-English verdict
    int active = 0;
    char which[24] = "";
    for (std::size_t i = 0; i < kPorts.size(); ++i) {
        if (count[i] >= 4) {
            const std::size_t len = std::strlen(which);
            std::snprintf(which + len, sizeof which - len, "%c ", kPorts[i]);
            ++active;
        }
    }
    if (active == 0) {
        line(7, "No port is changing. Spin the wheel - if still nothing:");
        line(8, "encoder/cable faulty, plug backwards, or shaft not turning it.");
    } else if (active == 1) {
        std::snprintf(buf, sizeof buf, "Only port %sis changing: the OTHER cable is", which);
        line(7, buf);
        line(8, "loose, backwards or damaged.");
    } else {
        std::snprintf(buf, sizeof buf, "Changing: %s- the encoder is ALIVE on these ports.", which);
        line(7, buf);
        line(8, "They must be a pair: A+B, C+D, E+F or G+H.");
    }

    char c0[20], c1[20];
    std::snprintf(c0, sizeof c0, "A%ld B%ld C%ld D%ld  ", count[0] % 1000, count[1] % 1000,
                  count[2] % 1000, count[3] % 1000);
    std::snprintf(c1, sizeof c1, "E%ld F%ld G%ld H%ld  ", count[4] % 1000, count[5] % 1000,
                  count[6] % 1000, count[7] % 1000);
    static int t = 0;
    if (++t % 2) {
        master.print(0, 0, "%s", c0);
    } else {
        master.print(1, 0, "%s", c1);
    }
}

void drawEncoders() {
    char buf[80];
    long v[4];
    for (std::size_t p = 0; p < encoders.size(); ++p) {
        v[p] = encoders[p] ? static_cast<long>(encoders[p]->get_value()) : 0;
        std::snprintf(buf, sizeof buf, "Pair %c/%c:  %7ld   (360 = one turn)", kPorts[2 * p],
                      kPorts[2 * p + 1], v[p]);
        line(3 + static_cast<int>(p), buf);
    }
    line(8, "The pair whose count moves is where the encoder is.");
    static int t = 0;
    if (++t % 2) {
        master.print(0, 0, "AB%ld CD%ld      ", v[0], v[1]);
    } else {
        master.print(1, 0, "EF%ld GH%ld      ", v[2], v[3]);
    }
}

}  // namespace

void initialize() {
    startRaw();
    pros::Task samplerTask(sampler, nullptr, "adi sampler");
    drawHeader();
}

void disabled() {}
void competition_initialize() {}
void autonomous() {}

void opcontrol() {
    master.clear();
    while (true) {
        if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {
            dataLock.take();
            rawMode = !rawMode;
            if (rawMode) {
                startRaw();
            } else {
                startEncoders();
            }
            dataLock.give();
            drawHeader();
            master.clear();
        }
        if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_X)) {
            dataLock.take();
            if (rawMode) {
                changes.fill(0);
            } else {
                for (auto& e : encoders) {
                    if (e) e->reset();
                }
            }
            dataLock.give();
        }
        if (rawMode) {
            drawRaw();
        } else {
            drawEncoders();
        }
        pros::delay(100);
    }
}
