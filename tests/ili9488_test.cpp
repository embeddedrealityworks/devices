// The ILI9488 on a mock SPI bus and pins: commands with DC, the window and
// pixel bytes of fill() and text(), clipping and errors.
#include "mocks.hpp"

#include <hal/device/ili9488.hpp>

#include <boost/ut.hpp>

#include <cstdint>
#include <string>

namespace hal = erworks::hal;
using namespace hal::units;
using mock::reset;
using mock::wire;

namespace {
// 'L'/'H' CS low/high, 'c'/'d' DC command/data, 'r'/'R' reset low/high,
// bytes as two hex digits.
using lcd = hal::device::ili9488<mock::spi,
                                 mock::pin<'L', 'H'>{},
                                 mock::pin<'c', 'd'>{},
                                 mock::pin<'r', 'R'>{}>;
static_assert(hal::pixel_display<lcd>);
} // namespace

auto main() -> int {
  using namespace boost::ut;

  "init: reset pulse, sleep out, COLMOD 18 bit, MADCTL landscape, on"_test =
    [] {
      reset();
      expect(mock::wait(lcd::init()).has_value());
      expect(wire == "HRrR"
                     "Lc11dH"
                     "Lc3Ad66H"
                     "Lc36d28H"
                     "Lc29dH")
        << wire;
    };

  "fill: window, RAMWR, then 3 bytes a pixel"_test = [] {
    reset();
    expect(mock::wait(lcd::fill(1, 2, 2, 1, {0x12, 0x34, 0x56})).has_value());
    expect(wire == "L"
                   "c2Ad00010002"
                   "c2Bd00020002"
                   "c2Cd"
                   "123456123456"
                   "H")
      << wire;
  };

  "fill: clipped to the screen, nothing off it"_test = [] {
    reset();
    expect(mock::wait(lcd::fill(479, 319, 5, 5, lcd::white)).has_value());
    expect(wire == "Lc2Ad01DF01DFc2Bd013F013Fc2CdFFFFFFH") << wire;
    reset();
    expect(mock::wait(lcd::fill(480, 0, 5, 5, lcd::white)).has_value());
    expect(wire.empty()) << wire;
  };

  "fill: more pixels than a chunk go out in several writes"_test = [] {
    reset();
    mock::writes_left = 5; // CASET, its params, RASET, its params, RAMWR...
    auto const r      = mock::wait(lcd::fill(0, 0, 100, 1, lcd::red));
    expect(not r and r.error() == hal::Error::timeout); // ...then the pixels
    expect(wire.back() == 'H'); // CS goes up on an error
    reset();
    expect(mock::wait(lcd::fill(0, 0, 100, 1, lcd::red)).has_value());
    // CS, CASET and RASET (c + op + d + 8 hex), RAMWR (c2Cd), 100 pixels, CS
    expect(wire.size() == 1 + 12 + 12 + 4 + 100 * 6 + 1) << wire.size();
  };

  "pixel_display fill: the same bytes as the old fill"_test = [] {
    reset();
    expect(mock::wait(lcd::fill(hal::rect{1, 2, 2, 1}, {0x12, 0x34, 0x56}))
             .has_value());
    expect(wire == "L"
                   "c2Ad00010002"
                   "c2Bd00020002"
                   "c2Cd"
                   "123456123456"
                   "H")
      << wire;
  };

  "text: one 6x8 cell a character, fg on bg"_test = [] {
    reset();
    auto const x = mock::wait(lcd::text(10, 20, "!", lcd::white, lcd::black));
    expect(x.has_value() and *x == 16U);
    // '!' is column 2 = 0x5F: rows 0-4 and 6 lit.
    std::string px;
    for (unsigned row = 0; row < 8; ++row) {
      for (unsigned col = 0; col < 6; ++col) {
        bool const on  = col == 2 and ((0x5FU >> row) & 1U);
        px            += on ? "FFFFFF" : "000000";
      }
    }
    expect(wire == "Lc2Ad000A000Fc2Bd0014001Bc2Cd" + px + "H");
  };

  "text: scale 2 doubles the cell; past the right edge is left out"_test = [] {
    reset();
    auto const x =
      mock::wait(lcd::text(470, 0, "ab", lcd::white, lcd::black, 2));
    expect(x.has_value() and *x == 470U) << *x; // 12 px cell: no room
    expect(wire.empty());
    auto const y = mock::wait(lcd::text(0, 0, "a", lcd::white, lcd::black, 2));
    expect(y.has_value() and *y == 12U);
    expect(wire.starts_with("Lc2Ad0000000Bc2Bd0000000F")) << wire;
  };
}
