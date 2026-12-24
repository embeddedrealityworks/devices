// The FT6206 on a mock I2C bus: the vendor check, a touch point from
// TD_STATUS and P1_XH..P1_YL, no touch.
#include "mocks.hpp"

#include <hal/device/ft6206.hpp>

#include <boost/ut.hpp>

#include <cstdint>
#include <vector>

namespace hal = erworks::hal;
using namespace hal::units;
using bytes = std::vector<std::uint8_t>;

namespace {
using touch = hal::device::ft6206<mock::i2c>;
static_assert(hal::touch_panel<touch>);
} // namespace

auto main() -> int {
  using namespace boost::ut;

  "init: FocalTech's id passes, another is absent"_test = [] {
    mock::reset();
    mock::replies = {{0x11}, {0x00}};
    expect(mock::wait(touch::init()).has_value());
    expect(mock::to == 0x38 and mock::sent[0] == bytes{0xA8});
    auto const r = mock::wait(touch::init());
    expect(not r and r.error() == hal::Error::absent);
  };

  "touch: one point, 12-bit coordinates, event bits dropped"_test = [] {
    mock::reset();
    mock::replies = {
      {0x01, 0x81, 0x23, 0x40, 0xEF}
    }; // x 0x123, y 0x0EF
    auto const p = mock::wait(touch::touch());
    expect(p.has_value() and p->has_value());
    expect((*p)->x == 0x123 and (*p)->y == 0xEF);
    expect(mock::sent[0] == bytes{0x02});
  };

  "touch: none, and the 0x0F after power-up, are no point"_test = [] {
    mock::reset();
    mock::replies = {
      {0x00, 0, 0, 0, 0},
      {0x0F, 0, 0, 0, 0}
    };
    expect(mock::wait(touch::touch())->has_value() == false);
    expect(mock::wait(touch::touch())->has_value() == false);
  };
}
