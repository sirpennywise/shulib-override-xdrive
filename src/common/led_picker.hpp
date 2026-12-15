#pragma once
//
// led_picker.hpp -- the LED COLOUR PICKER: a row of colour squares on the brain's screen; tapping one
// sets the addressable LED strip (5 V WS2812B / SK6812 "RGBIC") on a 3-wire port to that colour, and
// tapping the lit one again turns the strip off. PROS-FREE on purpose: the colours, the squares, the
// hit test and the toggle live here; the program that shows it (src/programs/xdrive_program.cpp) owns
// the pros::adi::Led and the painting.
//
// WIRING (the team's cable: white top, orange middle, black bottom):
//   white  = signal -> the strip's DIN / Data  (the INPUT end: the strip's arrows point away)
//   orange = +5 V   -> the strip's +5V / VCC
//   black  = ground -> the strip's GND
// Check with a meter first: ~5 V between orange and black at the brain's port.

#include <cstddef>
#include <cstdint>

#include "shulib/ui/touch_panel.hpp"

namespace shulib::bench {

/// The 3-wire port the strip plugs into ('A'..'H').
inline constexpr std::uint8_t kLedPort = 'C';
/// How many LEDs are on the strip. SET THIS to the strip's real count (a few extra is harmless).
inline constexpr std::uint32_t kLedCount = 70;
/// Brightness out of 255. The 3-wire ports share a small 5 V supply and each LED draws up to
/// ~60 mA at full white: keep this low, raise it only with a short strip.
inline constexpr std::uint32_t kLedBrightness = 64;

/// The colours offered, as 0xRRGGBB at full brightness (also the squares' colours on the screen).
inline constexpr std::uint32_t kLedColours[] = {
    0xFF0000,  // red
    0x00FF00,  // green
    0x0000FF,  // blue
    0xFFFF00,  // yellow
    0xFF00FF,  // purple
    0xFF00FF,  // CHASE (kChaseIndex): purple, kChaseRun on / kChaseRun off, moving along the strip
};
inline constexpr std::size_t kLedColourCount = sizeof kLedColours / sizeof kLedColours[0];

// ── layout: one row of squares along the bottom, under the live-position text (which ends ~y 172) ──
inline constexpr std::int16_t kSwatchY0 = 182;
inline constexpr std::int16_t kSwatchY1 = 232;
inline constexpr std::int16_t kSwatchX0 = 8;
inline constexpr std::int16_t kSwatchW = 70;
inline constexpr std::int16_t kSwatchGap = 8;

/// Square `i`'s rectangle on the screen.
[[nodiscard]] constexpr ui::Rect swatchRect(std::size_t i) noexcept {
    const auto x0 = static_cast<std::int16_t>(kSwatchX0 + static_cast<std::int16_t>(i) * (kSwatchW + kSwatchGap));
    return ui::Rect{x0, kSwatchY0, static_cast<std::int16_t>(x0 + kSwatchW), kSwatchY1};
}
static_assert(ui::onScreen(swatchRect(0)) && ui::onScreen(swatchRect(kLedColourCount - 1)),
              "led_picker: every colour square must be on screen");

/// The square a touch at (x, y) hit, or -1.
[[nodiscard]] constexpr int swatchHit(int x, int y) noexcept {
    for (std::size_t i = 0; i < kLedColourCount; ++i) {
        if (ui::contains(swatchRect(i), x, y)) {
            return static_cast<int>(i);
        }
    }
    return -1;
}

/// `rgb` scaled to kLedBrightness.
[[nodiscard]] constexpr std::uint32_t dimmed(std::uint32_t rgb) noexcept {
    const std::uint32_t r = ((rgb >> 16) & 0xFF) * kLedBrightness / 255;
    const std::uint32_t g = ((rgb >> 8) & 0xFF) * kLedBrightness / 255;
    const std::uint32_t b = (rgb & 0xFF) * kLedBrightness / 255;
    return (r << 16) | (g << 8) | b;
}

// ── the CHASE square: blocks of kChaseRun lit LEDs and kChaseRun dark ones, stepping along ──
/// The square that runs the chase (the last one).
inline constexpr int kChaseIndex = static_cast<int>(kLedColourCount) - 1;
/// LEDs per lit block, and per dark gap.
inline constexpr std::uint32_t kChaseRun = 4;
/// How often the chase moves one LED along, in milliseconds (smaller = faster).
inline constexpr std::uint32_t kChaseStepMs = 100;

/// LED `pixel`'s colour at chase step `step`: lit (the chase colour, dimmed) or off. Each step moves
/// the pattern one LED away from the brain.
[[nodiscard]] constexpr std::uint32_t chasePixel(std::uint32_t pixel, std::uint32_t step) noexcept {
    constexpr std::uint32_t period = 2 * kChaseRun;
    const std::uint32_t phase = (pixel + period - step % period) % period;
    return phase < kChaseRun ? dimmed(kLedColours[kChaseIndex]) : 0u;
}
static_assert(chasePixel(0, 0) != 0 && chasePixel(kChaseRun - 1, 0) != 0 && chasePixel(kChaseRun, 0) == 0
                  && chasePixel(2 * kChaseRun - 1, 0) == 0 && chasePixel(2 * kChaseRun, 0) != 0,
              "led_picker: the chase is kChaseRun on, kChaseRun off, repeating");
static_assert(chasePixel(1, 1) == chasePixel(0, 0) && chasePixel(0, 1) == 0,
              "led_picker: each step moves the pattern one LED along");

/// Which colour is lit (-1: off). tap() applies one tap on square `i`: a new colour lights it, the
/// lit one turns the strip off.
class LedPicker {
public:
    [[nodiscard]] int selected() const noexcept { return selected_; }
    /// True while the chase square is the lit one (the program animates it with chasePixel()).
    [[nodiscard]] bool chasing() const noexcept { return selected_ == kChaseIndex; }
    /// What the strip should show now (0 = off).
    [[nodiscard]] std::uint32_t stripColour() const noexcept {
        return selected_ < 0 ? 0u : dimmed(kLedColours[selected_]);
    }
    void tap(int i) noexcept { selected_ = (i == selected_) ? -1 : i; }

private:
    int selected_ = -1;
};

}  // namespace shulib::bench
