// The SH1106 on a mock I2C bus: page addressing with the 2-column offset,
// eight page transfers a frame, and the hal::pixel_display canvas.
#include "mocks.hpp"

#include <hal/device/sh1106.hpp>

#include <boost/ut.hpp>

#include <cstdint>
#include <vector>

namespace hal = erworks::hal;
using namespace hal::units;
using bytes = std::vector<std::uint8_t>;

namespace {
using oled = hal::device::sh1106<mock::i2c>;
static_assert(hal::pixel_display<oled>);
} // namespace

auto main() -> int {
  using namespace boost::ut;

  "init: display off first, on last, no charge pump or addressing mode"_test =
    [] {
      mock::reset();
      expect(mock::wait(oled::init()).has_value());
      expect(mock::to == 0x3C);
      expect(mock::sent.front() == bytes{0x00, 0xAE});
      expect(mock::sent.back() == bytes{0x00, 0xAF});
      for (auto const &s : mock::sent) {
        expect(s[1] != 0x8D and s[1] != 0x20) << s[1];
      }
    };

  "show: per page, B0+page, column 2 (0x02, 0x10), then 128 data bytes"_test =
    [] {
      mock::reset();
      oled::frame f{};
      f.set(0, 0);    // page 0, first byte
      f.set(127, 63); // page 7, last byte
      expect(mock::wait(oled::show(f)).has_value());
      expect(mock::sent.size() == 8U * 4U);
      expect(mock::sent[0] == bytes{0x00, 0xB0});
      expect(mock::sent[1] == bytes{0x00, 0x02});
      expect(mock::sent[2] == bytes{0x00, 0x10});
      expect(mock::sent[3].size() == 129U and mock::sent[3][0] == 0x40 and
             mock::sent[3][1] == 0x01);
      expect(mock::sent[28] == bytes{0x00, 0xB7});
      expect(mock::sent[31].back() == 0x80);
    };

  "pixel_display: fill and blit draw into the canvas, flush sends it"_test =
    [] {
      mock::reset();
      expect(mock::wait(oled::fill({-2, 0, 4, 1}, {true}))
               .has_value()); // columns 0, 1
      std::array<hal::mono, 2> const px{
        {{false}, {true}}
      };
      expect(mock::wait(oled::blit({0, 8, 2, 1}, px))
               .has_value()); // page 1: column 1
      expect(mock::wait(oled::flush()).has_value());
      expect(mock::sent[3][1] == 0x01 and mock::sent[3][2] == 0x01 and
             mock::sent[3][3] == 0x00);
      expect(mock::sent[7][1] == 0x00 and mock::sent[7][2] == 0x01);
      std::array<hal::mono, 3> const wrong{};
      expect(not mock::wait(oled::blit({0, 0, 2, 1}, wrong)).has_value());
    };
}
