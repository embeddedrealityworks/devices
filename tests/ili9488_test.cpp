// The ILI9488 on a mock SPI bus and pins: commands with DC, the window and
// pixel bytes of fill() and text(), clipping and errors.
#include "mocks.hpp"

#include <hal/device/ili9488.hpp>

#include <boost/ut.hpp>
#include <fonts/spleen_6x12.hpp>

#include <algorithm>
#include <cstdint>
#include <format>
#include <span>
#include <string>
#include <vector>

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
      auto const start = mock::clock::time;
      expect(mock::wait(lcd::init()).has_value());
      // Reset low for 100 ms, 120 ms after it and 120 ms after sleep out.
      expect(mock::clock::time - start >= 340 * mock::ms);
      expect(wire == "HrR"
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

  "blit: every pixel in order, over several chunks"_test = [] {
    std::vector<hal::rgb888> px;
    std::string              want = "Lc2Ad00000081c2Bd00000001c2Cd";
    for (unsigned i = 0; i < 260; ++i) {
      px.push_back(
        {static_cast<std::uint8_t>(i), static_cast<std::uint8_t>(i >> 8U), 7});
      want += std::format("{:02X}{:02X}07", i & 0xFFU, i >> 8U);
    }
    reset();
    expect(mock::wait(lcd::blit(hal::rect{0, 0, 130, 2}, px)).has_value());
    expect(wire == want + "H");
  };

  "each chunk is encoded while the one before is sent"_test = [] {
    static std::vector<hal::rgb888> px;
    static std::string              sent;
    px.assign(4 * 64 + 1, {1, 1, 1});
    reset();
    // Changes the pixels while a chunk is sent: too late for the next one.
    mock::on_write = [](std::span<std::uint8_t const> tx) {
      if (tx.size() != 1 and tx.size() != 4) { // not a command or its window
        sent += std::format("{}:{}-{} ", tx.size(), tx.front(), tx.back());
        auto const v = static_cast<std::uint8_t>(px[0].r + 1);
        std::ranges::fill(px, hal::rgb888{v, v, v});
      }
    };
    expect(mock::wait(lcd::blit(hal::rect{0, 0, 257, 1}, px)).has_value());
    expect(sent == "192:1-1 192:1-1 192:2-2 192:3-3 3:4-4 ") << sent;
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

  "text: another font, UTF-8, cut at the edge by characters"_test = [] {
    namespace fonts = erworks::fonts;
    reset();
    // 6x12 cells, room for two: U+00E4 is two bytes but one cell.
    auto const x =
      mock::wait(lcd::text(480 - 13, 0, "\u00E4\u00F6x", lcd::white, lcd::black,
                           1, fonts::spleen_6x12));
    expect(x.has_value() and *x == 479U) << *x;
    std::string px;
    for (unsigned y = 0; y < 12; ++y) {
      for (unsigned c = 0; c < 6; ++c) {
        bool const on =
          fonts::spleen_6x12.lit(fonts::spleen_6x12.glyph(U'\u00E4'), c, y);
        px += on ? "FFFFFF" : "000000";
      }
    }
    expect(wire.starts_with("Lc2Ad01D301D8c2Bd0000000Bc2Cd" + px + "H"));
    expect(wire.size() == 2 * (px.size() + 30)) << wire.size();
  };
}
