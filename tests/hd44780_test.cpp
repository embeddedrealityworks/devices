// The HD44780 behind a PCF8574 on a mock I2C bus: the 4-bit init, each
// nibble as EN high then low with the backlight on, cursor addresses.
#include "mocks.hpp"

#include <hal/device/hd44780.hpp>

#include <boost/ut.hpp>

#include <cstdint>
#include <vector>

namespace hal = erworks::hal;
using namespace hal::units;
using bytes = std::vector<std::uint8_t>;

namespace {
using lcd  = hal::device::hd44780<mock::i2c, mock::clock>;
using lcd4 = hal::device::hd44780<mock::i2c, mock::clock, 0x3F, 20, 4>;
static_assert(hal::text_display<lcd>);

// The two port bytes of a nibble: EN (0x04) high then low, backlight 0x08.
auto port(std::uint8_t n, bool rs) -> bytes {
  auto const p = static_cast<std::uint8_t>(n << 4U | 0x08U | (rs ? 1U : 0U));
  return {static_cast<std::uint8_t>(p | 0x04U), p};
}
} // namespace

auto main() -> int {
  using namespace boost::ut;

  "init: 3, 3, 3, 2, then 0x28, 0x0C, 0x06, clear"_test = [] {
    mock::reset();
    expect(lcd::init(10 * ms).has_value());
    expect(mock::to == 0x27);
    std::vector<bytes> const want{port(3, false), port(3, false), port(3, false), port(2, false),
                                  port(2, false), port(8, false), port(0, false), port(0xC, false),
                                  port(0, false), port(6, false), port(0, false), port(1, false)};
    expect(mock::sent == want);
  };

  "write: characters with RS, high nibble first"_test = [] {
    mock::reset();
    expect(lcd::write("A", 10 * ms).has_value()); // 0x41
    expect(mock::sent == std::vector<bytes>{port(4, true), port(1, true)});
  };

  "cursor: DDRAM rows 0x00, 0x40, then columns on (20x4: 0x14, 0x54)"_test = [] {
    mock::reset();
    expect(lcd::cursor(3, 1, 10 * ms).has_value()); // 0xC3
    expect(mock::sent == std::vector<bytes>{port(0xC, false), port(3, false)});
    mock::reset();
    expect(lcd4::cursor(0, 3, 10 * ms).has_value()); // 0x80 | 0x54 = 0xD4
    expect(mock::to == 0x3F);
    expect(mock::sent == std::vector<bytes>{port(0xD, false), port(4, false)});
    expect(not lcd::cursor(16, 0, 10 * ms).has_value());
    expect(not lcd::cursor(0, 2, 10 * ms).has_value());
  };

  "a bus error stops the sequence"_test = [] {
    mock::reset();
    mock::outcome = std::unexpected(hal::Error::nack);
    expect(not lcd::write("AB", 10 * ms).has_value());
    expect(mock::sent.size() == 1U);
  };
}
