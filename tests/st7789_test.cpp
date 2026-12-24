// The ST7789 on a mock SPI bus and pins: init, the window with the RAM
// offset, RGB565 bytes, fill/blit clipping (the MIPI DCS part it shares with
// the ILI9488), and text.
#include "mocks.hpp"

#include <hal/device/st7789.hpp>

#include <boost/ut.hpp>

#include <array>
#include <cstdint>

namespace hal = erworks::hal;
using namespace hal::units;
using mock::wire;

namespace {
using lcd     = hal::device::st7789<mock::spi,
                                    mock::pin<'L', 'H'>{},
                                    mock::pin<'c', 'd'>{},
                                    mock::pin<'r', 'R'>{},
                                    240,
                                    240>;
// Flipped 240x240: the glass is the RAM's last 240 rows.
using flipped = hal::device::st7789<mock::spi,
                                    mock::pin<'L', 'H'>{},
                                    mock::pin<'c', 'd'>{},
                                    mock::pin<'r', 'R'>{},
                                    240,
                                    240,
                                    0,
                                    80>;
static_assert(hal::pixel_display<lcd>);
static_assert(lcd::width == 240 and lcd::height == 240);
constexpr auto red = hal::rgb565::from(255, 0, 0); // F800
} // namespace

auto main() -> int {
  using namespace boost::ut;

  "init: reset, SWRESET, sleep out, COLMOD 16 bit, MADCTL, INVON, on"_test =
    [] {
      mock::reset();
      expect(mock::wait(lcd::init()).has_value());
      expect(wire == "HRrR"
                     "Lc01dH"
                     "Lc11dH"
                     "Lc3Ad55H"
                     "Lc36d00H"
                     "Lc21dH"
                     "Lc29dH")
        << wire;
    };

  "fill: window, RAMWR, two bytes a pixel, high first"_test = [] {
    mock::reset();
    expect(mock::wait(lcd::fill({1, 2, 2, 1}, red)).has_value());
    expect(wire == "L"
                   "c2Ad00010002"
                   "c2Bd00020002"
                   "c2Cd"
                   "F800F800"
                   "H")
      << wire;
  };

  "fill: the RAM offset moves the window, not the clip"_test = [] {
    mock::reset();
    expect(mock::wait(flipped::fill({0, 239, 1, 5}, red)).has_value());
    expect(wire == "Lc2Ad00000000c2Bd013F013Fc2CdF800H")
      << wire; // row 239 + 80 = 319
  };

  "fill: off the screen draws nothing; partly off is cut"_test = [] {
    mock::reset();
    expect(mock::wait(lcd::fill({240, 0, 5, 5}, red)).has_value());
    expect(mock::wait(lcd::fill({-5, 0, 5, 5}, red)).has_value());
    expect(wire.empty()) << wire;
    expect(mock::wait(lcd::fill({-1, -1, 2, 2}, red)).has_value());
    expect(wire == "Lc2Ad00000000c2Bd00000000c2CdF800H") << wire;
  };

  "blit: row by row from the span, clipped by skipping"_test = [] {
    mock::reset();
    std::array<hal::rgb565, 4> const px{
      {{0x0001}, {0x0002}, {0x0003}, {0x0004}}
    };
    expect(mock::wait(lcd::blit({0, 0, 2, 2}, px)).has_value());
    expect(wire == "Lc2Ad00000001c2Bd00000001c2Cd0001000200030004H") << wire;
    mock::reset();
    expect(
      mock::wait(lcd::blit({-1, 0, 2, 2}, px)).has_value()); // left column cut
    expect(wire == "Lc2Ad00000000c2Bd00000001c2Cd00020004H") << wire;
  };

  "blit: the span must match the rectangle"_test = [] {
    mock::reset();
    std::array<hal::rgb565, 3> const px{};
    auto const r = mock::wait(lcd::blit({0, 0, 2, 2}, px));
    expect(not r and r.error() == hal::Error::bus);
    expect(wire.empty());
  };

  "text: one 6x8 cell, fg on bg"_test = [] {
    mock::reset();
    auto const x = mock::wait(lcd::text(0, 0, " ", red, red));
    expect(x.has_value() and *x == 6U);
    expect(wire.size() == 1 + 12 + 12 + 4 + 48 * 4 + 1) << wire.size();
  };
}
